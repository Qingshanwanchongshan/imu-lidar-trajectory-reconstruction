#include "loop_support.hpp"
#include <gtsam_points/ann/kdtree.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/optimizers/levenberg_marquardt_ext.hpp>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

using Cloud = gtsam_points::PointCloudCPU;
using Tree = gtsam_points::KdTree;
using Pose = gtsam::Pose3;

struct LoopSupport::Data {
  std::string dir;
  std::map<int, Cloud::Ptr> clouds;
  std::map<int, std::shared_ptr<Tree>> trees;

  Cloud::Ptr cloud(int i) {
    if (!clouds.count(i)) {
      std::ostringstream path;
      path << dir << '/' << std::setw(6) << std::setfill('0') << i;
      auto c = Cloud::load(path.str());
      if (!c || !c->size() || !c->covs) throw std::runtime_error("Invalid submap " + path.str());
      clouds[i] = c;
      trees[i] = std::make_shared<Tree>(c->points, c->size());
    }
    return clouds.at(i);
  }

  std::pair<double, double> fraction(int a, int b, const Pose& relative) {
    cloud(a);
    auto src = cloud(b);
    const auto tree = trees.at(a);
    const Eigen::Matrix4d transform = relative.matrix();
    int wide = 0, tight = 0;
    for (size_t i = 0; i < src->size(); ++i) {
      const Eigen::Vector4d p = transform * src->points[i];
      double d;
      size_t j;
      if (tree->knn_search(p.data(), 1, &j, &d, 1.) == 1 && d < 1.) {
        ++wide;
        if (d < .04) ++tight;
      }
    }
    return {double(wide)/src->size(), double(tight)/src->size()};
  }
};

LoopSupport::LoopSupport(const std::string& dir) : data(std::make_shared<Data>()) { data->dir = dir; }

Support LoopSupport::overlap(int a, int b, const Pose& relative) {
  const auto ab = data->fraction(a, b, relative);
  const auto ba = data->fraction(b, a, relative.inverse());
  return {ab.first, ba.first, ab.second, ba.second};
}

Pose LoopSupport::align(int a, int b, const Pose& initial, double& inliers) {
  auto target = data->cloud(a);
  auto source = data->cloud(b);
  if (source->size() > 10000) throw std::runtime_error("Tail source exceeds the 10000 point budget");
  auto factor = gtsam::make_shared<gtsam_points::IntegratedGICPFactor>(
      Pose(), 0, target, source, data->trees.at(a));
  factor->set_max_correspondence_distance(1.);
  gtsam::NonlinearFactorGraph factors;
  factors.add(factor);
  gtsam::Values init;
  init.insert(0, initial);
  gtsam_points::LevenbergMarquardtExtParams params;
  params.setMaxIterations(10);
  const auto result = gtsam_points::LevenbergMarquardtOptimizerExt(factors, init, params).optimize();
  factor->error(result);
  inliers = factor->inlier_fraction();
  return result.at<Pose>(0);
}
