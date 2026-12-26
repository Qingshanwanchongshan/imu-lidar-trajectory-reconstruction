#pragma once
#include <gtsam/geometry/Pose3.h>
#include <memory>
#include <string>

struct Support {
  double forward_1m, backward_1m, forward_20cm, backward_20cm;
};

class LoopSupport {
 public:
  explicit LoopSupport(const std::string& dir);
  Support overlap(int target, int source, const gtsam::Pose3& relative);
  gtsam::Pose3 align(int target, int source, const gtsam::Pose3& initial, double& inliers);
 private:
  struct Data;
  std::shared_ptr<Data> data;
};
