#pragma once
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace iire {
// Refine only the exported trajectory. The online iSAM2 state is left untouched.
inline gtsam::Values refine_export(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& initial) {
  using namespace gtsam;
  using symbol_shorthand::X;
  const auto start = std::chrono::steady_clock::now();
  std::ofstream log("/work/loop_refinement.csv");
  log << "completed,before,after,ms\n";
  try {
    NonlinearFactorGraph objective;
    size_t anchors = 0;
    for (const auto& factor : graph) {
      if (!factor) continue;
      if (dynamic_cast<const BetweenFactor<Pose3>*>(factor.get())) {
        objective.push_back(factor);
      } else if (factor->size() == 1 && factor->keys()[0] == X(0)) {
        ++anchors;
      } else {
        throw std::runtime_error("Expected a GLIM Pose3 graph");
      }
    }
    // This preset uses a linear damping factor on X(0). Fix the same gauge for LM.
    if (anchors != 1 || initial.size() == 0) throw std::runtime_error("Missing initial graph anchor");
    objective.emplace_shared<PriorFactor<Pose3>>(X(0), initial.at<Pose3>(X(0)), noiseModel::Isotropic::Sigma(6, 1e-5));
    const double before = objective.error(initial);
    LevenbergMarquardtParams params;
    params.setMaxIterations(150);
    params.setRelativeErrorTol(1e-9);
    params.setAbsoluteErrorTol(1e-10);
    const auto result = LevenbergMarquardtOptimizer(objective, initial, params).optimize();
    const double after = objective.error(result);
    if (!std::isfinite(before) || !std::isfinite(after) || after > before + 1e-8)
      throw std::runtime_error("Refinement did not preserve the objective");
    for (size_t i = 0; i < initial.size(); ++i)
      if (!result.at<Pose3>(X(i)).matrix().allFinite()) throw std::runtime_error("Invalid pose");
    const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start);
    log.precision(15);
    log << "1," << before << ',' << after << ',' << elapsed.count() << '\n';
    return result;
  } catch (const std::exception& e) {
    // Retain the original trajectory on failure. The runner marks the trial invalid.
    log << "0,,,\n";
    std::ofstream("/work/loop_refinement_error.txt") << e.what() << '\n';
    return initial;
  }
}
}  // namespace iire
