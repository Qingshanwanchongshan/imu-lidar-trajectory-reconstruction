#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <vector>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

namespace iire {
using Cloud = gtsam_points::PointCloudCPU;
using Vec = Eigen::Vector3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

bool enabled(char module);
unsigned seed();
void publish_up(double stamp, const Vec& up_lidar);
Cloud::Ptr balance(const Cloud::Ptr& original, const Cloud::Ptr& grid, double stamp,
                   const Vec& initial_up, double near, double far, int threads);
void log_filtered(double stamp, size_t count);

struct Directions {
  Mat6 information = Mat6::Identity();
  Eigen::Matrix<double, 6, 1> ratios = Eigen::Matrix<double, 6, 1>::Ones();
  Eigen::Matrix<double, 6, 1> weakest = Eigen::Matrix<double, 6, 1>::Zero();
  int weak = 0;
  bool valid = false;
};
enum class Weighting { Legacy, Vertical, Selective };
Directions analyze(const Mat6& hessian, Weighting mode = Weighting::Legacy, const Vec& up_imu = Vec::UnitZ());
gtsam::SharedNoiseModel match_noise(const gtsam::NonlinearFactorGraph& matching,
                                   const gtsam::Values& values, int id, double stamp, const Vec& up_imu);

struct Plane {
  const char* status = "insufficient";
  Vec center = Vec::Zero();  // centroid in IMU coordinates
  int count = 0;
  double tilt = 0;
  bool valid = false;
};
Plane detect(const std::vector<Eigen::Vector4d>& lidar, const Eigen::Isometry3d& imu_lidar,
             const Vec& up_imu, double near, double far, unsigned rng_seed);
struct Tracker {
  int consecutive = 0;
  double reference = 0, last_stamp = -1;
  bool accept(const Plane& plane, double height, double stamp, const char*& status);
};
void add_floor(gtsam::NonlinearFactorGraph& graph, gtsam::Key key, int id, double stamp,
               const std::vector<Eigen::Vector4d>& lidar, const Eigen::Isometry3d& imu_lidar,
               const Eigen::Isometry3d& predicted, double near, double far);
}  // namespace iire
