// Audit GLIM CPU pose-graph dumps without modifying their inputs. All distances in metres.
#include <gtsam/base/serialization.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include "loop_support.hpp"
#include <fstream>
#include <set>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {
using namespace gtsam;
using Edge = BetweenFactor<Pose3>;
using Graph = NonlinearFactorGraph;
using symbol_shorthand::X;

void require(bool ok, const std::string& msg) {
  if (!ok) throw std::runtime_error(msg);
}

struct Endpoints {
  Point3 first, last;
  explicit Endpoints(const std::string& file) {
    std::ifstream input(file);
    std::string line;
    int count = 0;
    while (std::getline(input, line)) {
      std::istringstream in(line);
      double time;
      require(bool(in >> time >> last.x() >> last.y() >> last.z()) && last.allFinite(), "Bad trajectory");
      if (count++ == 0) first = last;
    }
    require(count > 1, "Missing trajectory " + file);
  }
};

void audit(const std::string& dir) {
  Graph raw;
  Values saved;
  require(deserializeFromBinaryFile(dir + "/graph.bin", raw) &&
          deserializeFromBinaryFile(dir + "/values.bin", saved), "Cannot read graph");
  require(saved.size() > 1, "Need at least two submaps");
  const size_t n = saved.size();
  const auto pose = [](const Values& state, size_t i) { return state.at<Pose3>(X(i)); };
  const Endpoints trajectory(dir + "/traj_imu.txt");
  // Keep the endpoint offsets in the first/last submap coordinates throughout.
  const Point3 start = pose(saved, 0).transformTo(trajectory.first);
  const Point3 end = pose(saved, n-1).transformTo(trajectory.last);
  const auto delta = [&](const Values& state) -> Point3 {
    return pose(state, n-1).transformFrom(end) - pose(state, 0).transformFrom(start);
  };
  Graph steps, loops;
  Values chain;
  chain.insert(X(0), pose(saved, 0));
  // Replace GLIM's linear damping of the gauge with a tight first-pose prior.
  steps.emplace_shared<PriorFactor<Pose3>>(X(0), pose(saved, 0), noiseModel::Isotropic::Sigma(6, 1e-5));
  size_t anchors = 0;
  for (const auto& factor : raw) {
    if (!factor) continue;
    const auto* edge = dynamic_cast<const Edge*>(factor.get());
    if (!edge) {
      require(factor->size() == 1 && factor->keys()[0] == X(0), "Unexpected non-odometry factor");
      ++anchors;
    } else if (dynamic_cast<const noiseModel::Robust*>(edge->noiseModel().get())) {
      loops.push_back(factor);
    } else {
      const size_t i = chain.size();
      require(edge->key1() == X(i-1) && edge->key2() == X(i), "Non-sequential odometry");
      chain.insert(X(i), pose(chain, i-1).compose(edge->measured()));
      steps.push_back(factor);
    }
  }
  require(anchors == 1 && chain.size() == n, "Invalid GLIM pose graph");
  Graph full(steps);
  full.add(loops);
  LevenbergMarquardtParams params;
  params.setMaxIterations(150);
  params.setRelativeErrorTol(1e-9);
  params.setAbsoluteErrorTol(1e-10);
  auto solve = [&](const Graph& graph, const Values& init) {
    return LevenbergMarquardtOptimizer(graph, init, params).optimize();
  };
  const Values batch = solve(full, saved);
  LoopSupport support(dir);
  const auto passes = [](const Support& o) {
    return std::min(o.forward_20cm, o.backward_20cm) >= .35;
  };
  Graph filtered(steps);
  const auto show = [&](const char* mode, const Values& state, int k = -1) {
    const Point3 d = delta(state);
    std::cout << dir << ',' << n << ',' << loops.size() << ',' << mode << ',' << k << ','
              << d.x() << ',' << d.y() << ',' << d.z() << ',' << d.head<2>().norm() << ',' << d.norm()
              << ',' << steps.error(state) << ',' << loops.error(state);
    if (k >= 0) {
      const auto& e = dynamic_cast<const Edge&>(*loops[k]);
      std::cout << ',' << Symbol(e.key1()).index() << ',' << Symbol(e.key2()).index();
      for (const Values* v : std::vector<const Values*>{&chain, &saved, &batch, &state}) {
        const Vector r = e.unwhitenedError(*v);
        std::cout << ',' << r.head<3>().norm() << ',' << r.tail<3>().norm() << ',' << e.error(*v);
      }
    } else {
      std::cout << std::string(14, ',');
    }
    if (k >= 0) {
      const auto& e = dynamic_cast<const Edge&>(*loops[k]);
      const auto o = support.overlap(Symbol(e.key1()).index(), Symbol(e.key2()).index(), e.measured());
      if (passes(o)) filtered.push_back(loops[k]);
      std::cout << ',' << o.forward_1m << ',' << o.backward_1m << ',' << o.forward_20cm << ',' << o.backward_20cm;
    } else {
      std::cout << ",,,,";
    }
    std::cout << ",\n";
  };
  show("chain", chain);
  show("saved", saved);
  show("batch", batch);
  show("batch_from_chain", solve(full, chain));
  for (size_t k = 0; k < loops.size(); ++k) {
    Graph reduced(steps);
    for (size_t j = 0; j < loops.size(); ++j)
      if (k != j) reduced.push_back(loops[j]);
    show("omit", solve(reduced, batch), k);
  }

  // Counterfactual for this project's CPU preset. Use the saved relative poses
  // as registration initializers, not ground truth or an endpoint constraint.
  const size_t last = n - 1;
  std::set<size_t> present;
  for (const auto& e : loops)
    if (e->keys()[1] == X(last)) present.insert(Symbol(e->keys()[0]).index());
  Graph extended(full);
  show("gate", solve(filtered, chain));
  Graph gated_tail(filtered);
  const auto robust = noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.),
                                                 noiseModel::Isotropic::Sigma(6, .02));
  double travel = 0.;
  for (size_t j = last; j > 0; --j) {
    const size_t i = j-1;
    travel += pose(chain, i).range(pose(chain, j));
    const auto guess = pose(saved, i).between(pose(saved, last));
    if (travel < 5. || guess.translation().norm() > 5. || present.count(i)) continue;
    double inliers;
    const auto measured = support.align(i, last, guess, inliers);
    const auto o = support.overlap(i, last, measured);
    std::cout << dir << ',' << n << ',' << loops.size() << ",candidate,-1" << std::string(8, ',')
              << i << ',' << last << std::string(13, ',') << o.forward_1m << ',' << o.backward_1m
              << ',' << o.forward_20cm << ',' << o.backward_20cm << ',' << inliers << '\n';
    if (inliers >= .35) {
      extended.emplace_shared<Edge>(X(i), X(last), measured, robust);
      if (passes(o)) gated_tail.emplace_shared<Edge>(X(i), X(last), measured, robust);
    }
  }
  show("tail", solve(extended, batch));
  show("gate_tail", solve(gated_tail, chain));
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  std::cout << std::setprecision(13)
            << "dump,submaps,loops,mode,edge,dx,dy,dz,xy,xyz,odom_cost,all_loop_cost,from,to";
  for (auto label : {"chain", "saved", "batch", "omit"})
    std::cout << ',' << label << "_rad," << label << "_m," << label << "_cost";
  std::cout << ",forward_1m,backward_1m,forward_20cm,backward_20cm,gicp_inliers\n";
  for (int i = 1; i < argc; ++i) {
    try { audit(argv[i]); }
    catch (const std::exception& error) {
      std::cerr << argv[i] << ": " << error.what() << '\n';
      return 1;
    }
  }
}
