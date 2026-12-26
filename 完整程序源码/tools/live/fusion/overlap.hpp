#pragma once
#include <algorithm>
#include <cmath>

namespace iire {
enum class LoopGate { Strict, Asymmetric };

// Full-cloud fractions within 20 cm. An empty cloud has zero coverage.
inline bool accept_overlap(double forward, double backward, LoopGate gate) {
  if (!std::isfinite(forward) || !std::isfinite(backward) ||
      forward < 0 || forward > 1 || backward < 0 || backward > 1) return false;
  const auto [low, high] = std::minmax(forward, backward);
  if (gate == LoopGate::Strict) return low >= .35;
  // A smaller view can be contained in a larger one. Require reciprocal support
  // so a tiny patch cannot validate the match by itself.
  return gate == LoopGate::Asymmetric && high >= .40 && low >= .15;
}
}  // namespace iire
