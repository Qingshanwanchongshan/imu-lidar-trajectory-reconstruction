"""Add a completion marker for final bridge-replay saves, without changing the GLIM plugin ABI."""


def instrument(src, edit, policy, gate=None):
    # The mapping thread is the only producer. It does not insert another submap while in save().
    src = '#include <future>\n#include <chrono>\n#include <fstream>\n' + src
    src = edit(src, 'void GlobalMappingPoseGraph::save(const std::string& path) {\n  optimize();', r'''
// Control messages have no target. Their source owns the completion state.
struct SaveMarker : SubMapTarget {
  mutable std::promise<void> done;
};

void GlobalMappingPoseGraph::save(const std::string& path) {
  const auto marker = std::make_shared<SaveMarker>();
  auto ready = marker->done.get_future();
  const auto before = detected_loops.size();
  const auto start = std::chrono::steady_clock::now();
  loop_candidates.push_back(LoopCandidate{nullptr, marker, Eigen::Isometry3d::Identity()});
  const bool completed = ready.wait_for(std::chrono::seconds(60)) == std::future_status::ready;
  const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start);
  const auto after = detected_loops.size();
  std::ofstream("/work/loop_wait.csv") << "completed,ready_before,ready_after,wait_ms\n"
      << completed << ',' << before << ',' << after << ',' << elapsed.count() << '\n';
  if (!completed) logger->error("Timed out waiting for loop detection before save");
  optimize();''')
    src = edit(src, '  while (!kill_switch) {', '''  std::shared_ptr<const SaveMarker> marker;
  while (!kill_switch) {''')
    src = edit(src, '    auto new_candidates = loop_candidates.get_all_and_clear_wait();', '''    // Once the save marker arrives, drain any private backlog in normal-sized batches.
    auto new_candidates = marker ? std::vector<LoopCandidate>() : loop_candidates.get_all_and_clear_wait();
    if (!new_candidates.empty() && !new_candidates.back().target) {
      marker = std::static_pointer_cast<const SaveMarker>(new_candidates.back().source);
      new_candidates.pop_back();
    }''')
    src = edit(src, '    detected_loops.insert(factors);', '''    detected_loops.insert(factors);
    if (marker && candidates_buffer.empty()) {
      marker->done.set_value();
      marker.reset();
    }''')
    if policy in ('verified', 'refined'):
        gate = gate or 'asymmetric'
        if gate not in ('asymmetric', 'strict'):
            raise ValueError(f'Unknown loop gate: {gate}')
        src = '#include "overlap.hpp"\n#include <cstdlib>\n#include <limits>\n' + src
        src = edit(src, '    // Check the matching results.', r"""
    // Recheck the full clouds under the fitted transform. A narrow field of view can
    // yield high one-way inlier scores against a small patch of a much larger scan.
    const auto coverage = [](const SubMapTarget& target, const SubMapTarget& source,
                             const Eigen::Matrix4d& transform) {
      if (!target.submap->frame->size() || !source.submap->frame->size()) return 0.;
      const auto& cloud = *source.submap->frame;
      size_t count = 0;
      for (size_t j = 0; j < cloud.size(); ++j) {
        const Eigen::Vector4d p = transform * cloud.points[j];
        size_t index;
        double d2;
        if (target.tree->knn_search(p.data(), 1, &index, &d2, .04) == 1 && d2 < .04) ++count;
      }
      return double(count) / cloud.size();
    };
    static const char* requested_gate = std::getenv("IIRE_LOOP_GATE");
    if (requested_gate && std::string(requested_gate) != "@GATE@")
      throw std::runtime_error("Loop gate differs from compiled overlay");
    static std::ofstream log("/work/loop_overlap.csv");
    log.precision(std::numeric_limits<double>::max_digits10);
    if (log.tellp() == 0) log << "target,source,inliers,forward_20cm,backward_20cm,accepted\n";
    // Check the matching results.""".replace("@GATE@", gate))
        src = edit(src, '      // Create factor.', r"""      const auto& a = *candidates[i].target;
      const auto& b = *candidates[i].source;
      const double ab = coverage(a, b, T_target_source[i].matrix());
      const double ba = coverage(b, a, T_target_source[i].inverse().matrix());
      const bool accept = iire::accept_overlap(ab, ba, iire::LoopGate::@GATE@);
      log << a.submap->id << ',' << b.submap->id << ',' << inlier_fractions[i] << ','
          << ab << ',' << ba << ',' << accept << std::endl;
      if (!accept) continue;
      // Create factor.""".replace("@GATE@", gate.capitalize()))
    if policy == 'refined':
        src = '#include "refine.hpp"\n' + src
        src = edit(src, '  serializeToBinaryFile(isam2->calculateEstimate(), path + "/values.bin");', """
  const auto online = isam2->calculateEstimate();
  serializeToBinaryFile(online, path + "/values_isam.bin");
  const auto refined = iire::refine_export(serializable_factors, online);
  serializeToBinaryFile(refined, path + "/values.bin");
  for (size_t i = 0; i < submaps.size(); ++i)
    submaps[i]->T_world_origin = Eigen::Isometry3d(refined.at<gtsam::Pose3>(X(i)).matrix());""")
        # Restore submap origins so another save or update still sees the iSAM2 estimate.
        src = edit(src, '    submaps[i]->save((boost::format("%s/%06d") % path % i).str());\n  }',
                   '    submaps[i]->save((boost::format("%s/%06d") % path % i).str());\n  }\n  update_submaps();')
    return src
