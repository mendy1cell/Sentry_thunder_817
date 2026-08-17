#include <shinji/static_point_extractor.hpp>
#include <shinji/voxelset.hpp>  // Vector3iHash

#ifdef USE_UNORDERED_DENSE
#include <ankerl/unordered_dense.h>
#else
#include <unordered_map>
#include <unordered_set>
#endif

namespace shinji {

pcl::PointCloud<PointT>::Ptr StaticPointExtractor::extract(const std::vector<AlignFrame>& frames) {
  auto result = std::make_shared<pcl::PointCloud<PointT>>();
  if (frames.empty() || !frames.front().cloud) {
    return result;
  }

  // Reference pose: first frame. All frames are transformed here.
  const Eigen::Isometry3d ref_pose_inv = frames.front().pose.inverse();

  // Temporal voxel grid: voxel coord -> {frame_count, point_sum}
  struct VoxelData {
    int count{0};
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
  };

#ifdef USE_UNORDERED_DENSE
  using VoxelMap = ankerl::unordered_dense::map<Eigen::Vector3i, VoxelData, Vector3iHash>;
  using VoxelSeenSet = ankerl::unordered_dense::set<Eigen::Vector3i, Vector3iHash>;
#else
  using VoxelMap = std::unordered_map<Eigen::Vector3i, VoxelData, Vector3iHash>;
  using VoxelSeenSet = std::unordered_set<Eigen::Vector3i, Vector3iHash>;
#endif

  const double resolution = cfg_.voxel_resolution;

  VoxelMap voxels;
  voxels.reserve(frames.front().cloud->size());

  for (const auto& frame : frames) {
    if (!frame.cloud || frame.cloud->empty()) {
      continue;
    }

    // Transform this frame into the reference coordinate system.
    const Eigen::Isometry3f T = (ref_pose_inv * frame.pose).cast<float>();
    pcl::PointCloud<PointT> transformed;
    pcl::transformPointCloud(*frame.cloud, transformed, T);

    // Deduplicate within this frame: each voxel counted at most once per frame.
    VoxelSeenSet seen_this_frame;

    for (const auto& pt : transformed.points) {
      Eigen::Vector3i coord(
        static_cast<int>(std::floor(pt.x / resolution)),
        static_cast<int>(std::floor(pt.y / resolution)),
        static_cast<int>(std::floor(pt.z / resolution)));

      if (seen_this_frame.insert(coord).second) {
        auto& data = voxels[coord];
        data.count++;
        data.sum += Eigen::Vector3d(pt.x, pt.y, pt.z);
      }
    }
  }

  // Keep voxels seen in >= min_frame_count frames; output their average point.
  result->reserve(voxels.size());
  for (const auto& [coord, data] : voxels) {
    if (data.count >= cfg_.min_frame_count) {
      const Eigen::Vector3d avg = data.sum / static_cast<double>(data.count);
      PointT pt;
      pt.x = static_cast<float>(avg.x());
      pt.y = static_cast<float>(avg.y());
      pt.z = static_cast<float>(avg.z());
      result->push_back(pt);
    }
  }

  result->width = static_cast<uint32_t>(result->size());
  result->height = 1;
  result->is_dense = true;

  return result;
}

}  // namespace shinji
