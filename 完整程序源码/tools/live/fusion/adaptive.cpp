#include "fusion.hpp"
#include <Eigen/Eigenvalues>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <random>
#include <string>

namespace iire {
bool enabled(char module) {
  static const std::string modules = std::getenv("IIRE_MODULES") ? std::getenv("IIRE_MODULES") : "";
  return modules.find(module) != std::string::npos;
}

unsigned seed() {
  static const unsigned value = std::getenv("IIRE_SEED") ? std::stoul(std::getenv("IIRE_SEED")) : std::mt19937::default_seed;
  return value;
}

Directions analyze(const Mat6& hessian, Weighting mode, const Vec& up_imu) {
  Directions d;
  if (!hessian.allFinite()) return d;
  // Pose3 right tangent [rotation, translation]. Characteristic length = 1 m.
  Eigen::SelfAdjointEigenSolver<Mat6> eig(0.5 * (hessian + hessian.transpose()));
  if (eig.info() != Eigen::Success || eig.eigenvalues()[5] <= 1e-9) return d;
  d.ratios = eig.eigenvalues().cwiseMax(0.) / eig.eigenvalues()[5];
  d.weakest = eig.eigenvectors().col(0);
  if (mode != Weighting::Legacy && eig.eigenvalues()[0] < -1e-8 * eig.eigenvalues()[5]) return d;
  if (mode == Weighting::Selective) {
    // Smoothly join the minimum precision and the unmodified model. Only very weak
    // eigendirections are affected, including oblique ones in corridors.
    auto gain = d.ratios;
    for (int k = 0; k < 6; ++k) {
      const double t = std::clamp((.0045 - d.ratios[k]) / .0015, 0., 1.);
      gain[k] = 1. - .65 * t * t * (3. - 2. * t);
      if (gain[k] < 1.) ++d.weak;
    }
    d.information = eig.eigenvectors() * gain.asDiagonal() * eig.eigenvectors().transpose();
    d.valid = true;
    return d;
  }
  if (mode == Weighting::Vertical) {
    // In the current Pose3 right tangent, world up is R_world_imu^T * e_z.
    // Discard invalid curvature or attitude and fall back to the isotropic model.
    if (!up_imu.allFinite() || std::abs(up_imu.squaredNorm() - 1.) > 1e-4) return d;
    const Vec up = up_imu.normalized();
    const auto projection = (eig.eigenvectors().bottomRows<3>().transpose() * up).eval();
    // Sum over the eigenspace, so signs and bases in a repeated eigenspace do not matter.
    constexpr double cutoff = 0.006;
    constexpr double deadband = 0.10;
    constexpr double minimum = 0.35;
    const double deficit = ((1. - d.ratios.array() / cutoff).max(0.) * projection.array().square()).sum();
    const double loss = std::clamp((deficit - deadband) / (1. - deadband), 0., 1. - minimum);
    d.valid = true;
    d.weak = loss > 0. ? 1 : 0;
    d.information.bottomRightCorner<3, 3>() -= loss * up * up.transpose();
    return d;
  }
  d.weak = (d.ratios.array() < 0.01).count();
  const auto gain = (d.ratios / 0.01).cwiseMax(0.2).cwiseMin(1.0).eval();
  d.information = eig.eigenvectors() * gain.asDiagonal() * eig.eigenvectors().transpose();
  d.valid = true;
  return d;
}

gtsam::SharedNoiseModel match_noise(const gtsam::NonlinearFactorGraph& matching,
                                   const gtsam::Values& values, int id, double stamp, const Vec& up_imu) {
  const auto baseline = gtsam::noiseModel::Isotropic::Precision(6, 1e3);
  if (!enabled('A')) return baseline;
  // Only the unary scan-to-map factor is linearized, before IMU or floor factors.
  // Both resulting pose residuals use the current IMU's local tangent at zero error.
  const auto H = matching.linearize(values)->hessian().first;
  Directions d;
  static const auto mode = [] {
    const char* name = std::getenv("IIRE_A_MODE");
    if (name && std::string(name) == "vertical") return Weighting::Vertical;
    if (name && std::string(name) == "selective") return Weighting::Selective;
    return Weighting::Legacy;
  }();
  if (H.rows() == 6 && H.cols() == 6) d = analyze(H, mode, up_imu);
  static std::ofstream log("/work/fusion_A.csv");
  static int run = 0;
  if (log.tellp() == 0)
    log << "id,stamp,valid,weak,run,r0,r1,r2,r3,r4,r5,rx,ry,rz,tx,ty,tz,up_gain\n";
  run = d.weak ? run + 1 : 0;
  log << id << ',' << std::setprecision(17) << stamp << ',' << d.valid << ',' << d.weak << ',' << run;
  for (double v : d.ratios) log << ',' << v;
  for (double v : d.weakest) log << ',' << v;
  const double up_gain = d.valid ? up_imu.dot(d.information.bottomRightCorner<3, 3>() * up_imu) : 1.;
  log << ',' << up_gain << '\n';
  if (!d.valid || !d.weak) return baseline;
  return gtsam::noiseModel::Gaussian::Information(1e3 * d.information);
}
}  // namespace iire
