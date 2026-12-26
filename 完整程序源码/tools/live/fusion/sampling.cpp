#include "fusion.hpp"
#include <gtsam_points/ann/kdtree.hpp>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <numeric>
#include <random>
#include <unordered_map>

namespace iire {
namespace {
std::mutex guard;
Vec latest_up = Vec::UnitZ();
double latest_stamp = -1;
using Counts = std::array<int, 4>;
using Key = std::array<double, 3>;
struct Hash {
  size_t operator()(const Key& k) const {
    return std::hash<double>{}(k[0]) ^ (std::hash<double>{}(k[1]) << 1) ^ (std::hash<double>{}(k[2]) << 2);
  }
};
Key key(const Eigen::Vector4d& p) { return {p.x(), p.y(), p.z()}; }

// KNN covariance on the full cloud, independent of input ordering.
int category(const gtsam_points::KdTree& tree, const Cloud& cloud, int i, const Vec& up) {
  size_t ids[12];
  double dist[12];
  const auto n = tree.knn_search(cloud.points[i].data(), 12, ids, dist);
  if (n < 6) return 3;
  Vec sum = Vec::Zero();
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (size_t j = 0; j < n; ++j) {
    Vec v = (cloud.points[ids[j]] - cloud.points[i]).head<3>();
    sum += v;
    scatter.noalias() += v * v.transpose();
  }
  scatter.noalias() -= sum * sum.transpose() / double(n);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
  eig.computeDirect(scatter);
  if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 1e-9 ||
      eig.eigenvalues()[0] > 0.4 * eig.eigenvalues()[1]) return 3;
  const double alignment = std::abs(up.dot(eig.eigenvectors().col(0)));
  return alignment >= 0.93969262 ? 0 : alignment <= 0.34202014 ? 1 : 2;
}
}  // namespace

void publish_up(double stamp, const Vec& up_lidar) {
  std::lock_guard<std::mutex> lock(guard);
  latest_up = up_lidar.normalized();
  latest_stamp = stamp;
}

Cloud::Ptr balance(const Cloud::Ptr& original, const Cloud::Ptr& grid, double stamp,
                   const Vec& initial_up, double near, double far, int threads) {
  const auto start = std::chrono::steady_clock::now();
  Vec up = initial_up;
  double age = -1;
  {
    std::lock_guard<std::mutex> lock(guard);
    if (latest_stamp >= 0 && stamp >= latest_stamp && stamp - latest_stamp <= 0.5) {
      up = latest_up;
      age = stamp - latest_stamp;
    }
  }
  const int n = original->size(), k = grid->size();
  Counts pool{}, before{}, after{};
  Cloud::Ptr result = grid;
  int swapped = 0;
  if (k > 0 && k < n && n >= 12) {
    std::unordered_map<Key, std::vector<int>, Hash> lookup;
    lookup.reserve(n);
    for (int i = 0; i < n; ++i) lookup[key(original->points[i])].push_back(i);
    std::vector<int> chosen;
    std::vector<bool> used(n);
    for (int j = 0; j < k; ++j) {
      auto& bucket = lookup[key(grid->points[j])];
      if (bucket.empty()) throw std::runtime_error("C requires an index-preserving grid sampler");
      used[bucket.back()] = true;
      chosen.push_back(bucket.back());
      bucket.pop_back();
    }
    gtsam_points::KdTree tree(original->points, n);
    std::vector<int> bins(n, 3);
    std::array<std::vector<int>, 3> spare;
    // Per-point work only. Keep the RNG, quotas and output order serial.
#pragma omp parallel for schedule(static) num_threads(threads) if(threads > 1)
    for (int i = 0; i < n; ++i) {
      const double r2 = original->points[i].head<3>().squaredNorm();
      if (r2 > near * near && r2 < far * far)
        bins[i] = category(tree, *original, i, up);
    }
    for (int i = 0; i < n; ++i) {
      const int b = bins[i];
      ++pool[b];
      if (used[i]) ++before[b];
      else if (b < 3) spare[b].push_back(i);
    }
    after = before;
    const int quota = int(k * 0.15);
    std::mt19937 rng(seed() ^ unsigned(n));
    std::vector<int> slots(k);
    std::iota(slots.begin(), slots.end(), 0);
    std::shuffle(slots.begin(), slots.end(), rng);
    int cursor = 0;
    for (int b = 0; b < 3; ++b) {
      std::shuffle(spare[b].begin(), spare[b].end(), rng);
      while (after[b] < quota && !spare[b].empty() && cursor < k) {
        int& idx = chosen[slots[cursor++]];
        const int old = bins[idx];
        if (old < 3 && after[old] <= quota) continue;
        --after[old];
        idx = spare[b].back();
        spare[b].pop_back();
        ++after[b];
        ++swapped;
      }
    }
    if (swapped) result = gtsam_points::sample(original, chosen);
  }
  const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  static std::ofstream log("/work/fusion_C.csv");
  if (log.tellp() == 0)
    log << "stamp,input,k,output,swaps,up_age_s,ms,pool_h,pool_v,pool_other,pool_invalid,grid_h,grid_v,grid_other,grid_invalid,out_h,out_v,out_other,out_invalid\n";
  log << std::setprecision(17) << stamp << ',' << n << ',' << k << ',' << result->size()
      << ',' << swapped << ',' << age << ',' << ms;
  for (auto counts : {pool, before, after}) for (int v : counts) log << ',' << v;
  log << '\n';
  return result;
}

void log_filtered(double stamp, size_t count) {
  static std::ofstream log("/work/fusion_filtered.csv");
  if (log.tellp() == 0) log << "stamp,filtered\n";
  log << std::setprecision(17) << stamp << ',' << count << '\n';
}
}  // namespace iire
