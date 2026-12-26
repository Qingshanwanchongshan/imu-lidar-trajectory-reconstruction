#include "fusion.hpp"
#include "overlap.hpp"
#include <limits>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <gtsam/geometry/Pose3.h>

using namespace iire;
int checks = 0;
void check(bool ok, const char* message) {
  ++checks;
  if (!ok) throw std::runtime_error(message);
}

void test_overlap() {
  constexpr auto strict = LoopGate::Strict;
  constexpr auto asymmetric = LoopGate::Asymmetric;
  for (auto gate : {strict, asymmetric}) {
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity(), -.01, 1.01, 0.}) {
      check(!accept_overlap(invalid, 1., gate), "invalid or empty forward cloud");
      check(!accept_overlap(1., invalid, gate), "invalid or empty backward cloud");
    }
    check(!accept_overlap(0., 0., gate), "two empty clouds");
    check(accept_overlap(1., 1., gate), "full overlap");
  }
  check(accept_overlap(.35, .35, strict), "strict boundary");
  check(!accept_overlap(.7, std::nextafter(.35, 0.), strict), "strict floor");
  check(!accept_overlap(.15, .40, strict), "strict rejects containment");
  check(accept_overlap(.15, .40, asymmetric), "containment boundary");
  check(accept_overlap(.40, .15, asymmetric), "reversed containment");
  check(!accept_overlap(std::nextafter(.15, 0.), 1., asymmetric), "tiny patch");
  check(!accept_overlap(.35, std::nextafter(.40, 0.), asymmetric), "weak mutual match");
  check(!accept_overlap(.38, .28, asymmetric), "corridor ambiguity");
  check(accept_overlap(.68625, .192594, asymmetric), "unequal views");
}

int main() {
  test_overlap();
  const int overlap_checks = checks;
  Mat6 h = Mat6::Identity();
  h(4,4) = 0.002;
  auto d = analyze(h);
  check(d.valid && d.weak == 1 && std::abs(d.information(4,4) - 0.2) < 1e-10, "weak direction");
  check(std::abs(d.information(0,0) - 1) < 1e-10, "strong direction");
  check(!analyze(Mat6::Zero()).valid, "empty Hessian");
  check(analyze(Mat6::Identity()).weak == 0, "isotropic");

  Mat6 modes = Mat6::Identity();
  modes(3, 3) = .003;
  modes(4, 4) = .00375;
  modes(5, 5) = .0045;
  const auto smooth = analyze(modes, Weighting::Selective);
  check(smooth.valid && smooth.weak == 2, "selective gate count");
  check(std::abs(smooth.information(3, 3) - .35) < 1e-10 &&
        std::abs(smooth.information(4, 4) - .675) < 1e-10 &&
        std::abs(smooth.information(5, 5) - 1.) < 1e-10, "selective gain");
  modes(3, 3) = -.001;
  check(!analyze(modes, Weighting::Selective).valid, "reject indefinite Hessian");
  const Vec up = Vec::UnitZ();
  check(analyze(h, Weighting::Vertical, up).weak == 0, "ignore a weak horizontal mode");
  const Vec tilted = Vec(1, 0, 1).normalized();
  const Vec tangent = Vec(1, 0, -1).normalized();
  Mat6 tilt = Mat6::Identity();
  tilt.bottomRightCorner<3, 3>() -= tilted * tilted.transpose();
  const auto v = analyze(tilt, Weighting::Vertical, tilted);
  const auto weight = v.information.bottomRightCorner<3, 3>();
  check(v.valid && v.weak == 1 && (weight * tilted - .35 * tilted).norm() < 1e-10, "bound up precision");
  check((weight * tangent - tangent).norm() < 1e-10 && v.information.topRows<3>().isApprox(Mat6::Identity().topRows<3>()),
        "preserve horizontal and angular precision");
  check(analyze(1e6 * tilt, Weighting::Vertical, tilted).information.isApprox(v.information), "scale invariance");
  const Vec zero = Vec::Zero();
  check(!analyze(h, Weighting::Vertical, zero).valid && !analyze(-h, Weighting::Vertical, up).valid, "invalid input fallback");
  h(5, 5) = .0055;
  check(analyze(h, Weighting::Vertical, up).weak == 0, "small deficit in deadband");
  h(5, 5) = .002;
  check(analyze(h, Weighting::Vertical, up).weak == 1 && analyze(h, Weighting::Vertical, up).information(5, 5) > .35, "partial gain");
  const auto I = Eigen::Isometry3d::Identity();
  std::vector<Eigen::Vector4d> pts;
  for (int i = 0; i < 30; ++i)
    for (int j = 0; j < 25; ++j) pts.emplace_back(3, .08*i, .08*j - 1, 1);
  check(!detect(pts, I, up, .2, 10, 4).valid, "wall");
  for (int i = 0; i < 20; ++i)
    for (int j = 0; j < 16; ++j) pts.emplace_back(1 + .08*i, .08*j, -1.2, 1);
  auto floor = detect(pts, I, up, .2, 10, 4);
  check(floor.valid && floor.count == 320, "flat floor");
  auto ramp = pts;
  for (auto& p : ramp) p.z() -= .25*p.x();
  check(!detect(ramp, I, up, .2, 10, 4).valid, "ramp");
  Tracker t;
  const char* s;
  check(!t.accept(floor, 0, 0, s) && !t.accept(floor, 0, .1, s) &&
        t.accept(floor, .02, .2, s), "warmup");
  check(!t.accept(floor, .4, .3, s) && !t.accept(Plane{}, 0, .4, s), "exit");
  gtsam::NonlinearFactorGraph graph;
  for (int i = 1; i <= 3; ++i) add_floor(graph, 0, i, .1*i, pts, I, I, .2, 10);
  check(graph.size() == 1, "one factor after three frames");
  gtsam::Values values;
  values.insert(0, gtsam::Pose3());
  check(graph.error(values) < 1e-10, "reference height");
  values.update(0, gtsam::Pose3(gtsam::Rot3(), Vec(1, 2, .1)));
  check(graph.error(values) > 0.1, "vertical movement");
  auto raised = pts;
  for (auto& p : raised) p.z() -= .3;
  Eigen::Isometry3d predicted = I;
  predicted.translation().z() = .3;
  gtsam::NonlinearFactorGraph moved;
  add_floor(moved, 0, 4, .4, raised, I, predicted, .2, 10);
  values.update(0, gtsam::Pose3(predicted.matrix()));
  check(moved.size() == 1 && moved.error(values) < 1e-10, "preserve real lift");

  auto cloud = std::make_shared<Cloud>(pts);
  std::vector<int> indices(500);
  std::iota(indices.begin(), indices.end(), 0);
  auto grid = gtsam_points::sample(cloud, indices);
  auto sample = balance(cloud, grid, 0, up, .2, 10, 4);
  auto serial = balance(cloud, grid, 0, up, .2, 10, 1);
  int horizontal = 0;
  for (size_t i = 0; i < sample->size(); ++i) {
    check(sample->points[i] == serial->points[i], "parallel selection order");
    horizontal += sample->points[i].z() < -1.1;
  }
  check(sample->size() == 500 && horizontal == 75, "15 percent quota and budget");
  check(balance(cloud, cloud, 1, up, .2, 10, 4) == cloud, "no extra sampling");
  std::cout << checks << " synthetic checks passed, including " << overlap_checks << " loop overlap checks" << std::endl;
}
