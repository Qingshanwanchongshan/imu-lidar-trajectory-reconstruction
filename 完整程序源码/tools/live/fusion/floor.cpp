#include "fusion.hpp"
#include <Eigen/Eigenvalues>
#include <gtsam/geometry/Pose3.h>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <random>

namespace iire {
namespace {
// Scalar residual on an observed plane centroid. Do not penalize sensor height itself.
class FloorFactor final : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
  Vec center;
  double reference;
public:
  FloorFactor(gtsam::Key key, const Vec& c, double z)
      : NoiseModelFactorN(gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Huber::Create(1.5),
            gtsam::noiseModel::Isotropic::Sigma(1, 0.06)), key), center(c), reference(z) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& pose, gtsam::OptionalMatrixType H) const override {
    gtsam::Matrix36 J;
    const Vec p = pose.transformFrom(center, J);
    if (H) *H = J.row(2);
    return gtsam::Vector1(p.z() - reference);
  }
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<FloorFactor>(*this);
  }
};
}  // namespace

Plane detect(const std::vector<Eigen::Vector4d>& lidar, const Eigen::Isometry3d& imu_lidar,
             const Vec& up, double near, double far, unsigned rng_seed) {
  Plane p;
  std::vector<Vec> points;
  points.reserve(lidar.size());
  for (const auto& q : lidar) {
    const double r2 = q.head<3>().squaredNorm();
    if (!(r2 > near * near && r2 < far * far)) continue;
    const Vec v = imu_lidar * q.head<3>();
    if (up.dot(v) < -0.6) points.push_back(v);
  }
  if (points.size() < 80) return p;
  std::mt19937 rng(rng_seed);
  std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
  Vec normal = up;
  double offset = 0;
  p.status = "no_consensus";
  for (int it = 0; it < 96; ++it) {
    const Vec& a = points[pick(rng)];
    const Vec& b = points[pick(rng)];
    const Vec& c = points[pick(rng)];
    Vec n = (b - a).cross(c - a);
    if (n.squaredNorm() < 1e-8) continue;
    n.normalize();
    if (n.dot(up) < 0) n = -n;
    if (n.dot(up) < 0.984807753) continue;
    const double d = n.dot(a);
    if (d > -0.6) continue;
    int count = 0;
    for (const auto& x : points) count += std::abs(n.dot(x) - d) < 0.03;
    if (count > p.count) {
      p.count = count;
      normal = n;
      offset = d;
    }
  }
  if (p.count < 80) return p;
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (const auto& v : points) {
    if (std::abs(normal.dot(v) - offset) >= 0.03) continue;
    p.center += v;
    scatter.noalias() += v * v.transpose();
  }
  p.center /= p.count;
  scatter.noalias() -= p.count * p.center * p.center.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
  p.status = "degenerate";
  if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 1e-6) return p;
  normal = eig.eigenvectors().col(0);
  if (normal.dot(up) < 0) normal = -normal;
  p.tilt = std::acos(std::clamp(normal.dot(up), 0., 1.)) * 180. / M_PI;
  p.status = "slope";
  if (p.tilt > 5.) return p;  // stricter than the 10 degree proposal gate
  const auto axes = eig.eigenvectors().rightCols<2>();
  Eigen::Vector2d low = Eigen::Vector2d::Zero(), high = low;
  int below = 0;
  p.count = 0;
  for (const auto& v : points) {
    const Vec delta = v - p.center;
    const double distance = normal.dot(delta);
    if (distance < -0.15) ++below;
    if (std::abs(distance) >= 0.03) continue;
    ++p.count;
    const Eigen::Vector2d uv = axes.transpose() * delta;
    low = low.cwiseMin(uv);
    high = high.cwiseMax(uv);
  }
  p.status = "small_patch";
  if (p.count < 80 || (high - low).minCoeff() < 0.5) return p;
  p.status = "ambiguous";
  if (below >= std::max(40, p.count / 5)) return p;
  p.valid = true;
  p.status = "candidate";
  return p;
}

bool Tracker::accept(const Plane& p, double height, double stamp, const char*& status) {
  status = p.status;
  if (!p.valid || !std::isfinite(height)) {
    consecutive = 0;
    return false;
  }
  if (consecutive && (stamp <= last_stamp || stamp - last_stamp > 0.25 ||
                      std::abs(height - reference) > 0.15)) {
    consecutive = 0;
    status = "changed_plane";
  } else status = "warming";
  last_stamp = stamp;
  if (!consecutive) reference = height;
  ++consecutive;
  if (consecutive < 3) return false;
  status = "active";
  return true;
}

void add_floor(gtsam::NonlinearFactorGraph& graph, gtsam::Key key, int id, double stamp,
               const std::vector<Eigen::Vector4d>& lidar, const Eigen::Isometry3d& imu_lidar,
               const Eigen::Isometry3d& predicted, double near, double far) {
  static Tracker tracker;
  if (id == 1) tracker = Tracker{};
  const Vec up = predicted.linear().row(2).transpose();
  const Plane p = detect(lidar, imu_lidar, up, near, far, seed() + id);
  const double height = (predicted * p.center).z();
  const char* status;
  const bool active = tracker.accept(p, height, stamp, status);
  if (active) graph.emplace_shared<FloorFactor>(key, p.center, tracker.reference);
  static std::ofstream log("/work/fusion_B.csv");
  if (log.tellp() == 0)
    log << "id,stamp,status,inliers,tilt_deg,consecutive,active,predicted_residual_m\n";
  log << id << ',' << std::setprecision(17) << stamp << ',' << status << ',' << p.count
      << ',' << p.tilt << ',' << tracker.consecutive << ',' << active << ',';
  if (p.valid) log << height - tracker.reference;
  log << '\n';
}
}  // namespace iire
