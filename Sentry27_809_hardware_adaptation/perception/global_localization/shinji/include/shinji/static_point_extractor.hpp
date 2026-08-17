#pragma once

#include <shinji/utility.hpp>

namespace shinji {

struct StaticExtractorConfig {
  bool enable{false};
  int min_frame_count{5};
  double voxel_resolution{0.15};
};

class StaticPointExtractor {
public:
  explicit StaticPointExtractor(const StaticExtractorConfig& cfg) : cfg_(cfg) {}

  // Transform all frames into the first frame's coordinate system,
  // build a temporal voxel grid, and keep only voxels seen in
  // >= min_frame_count frames. Moving objects (other robots) appear
  // in different voxels each frame and are filtered out.
  pcl::PointCloud<PointT>::Ptr extract(const std::vector<AlignFrame>& frames);

private:
  StaticExtractorConfig cfg_;
};

}  // namespace shinji
