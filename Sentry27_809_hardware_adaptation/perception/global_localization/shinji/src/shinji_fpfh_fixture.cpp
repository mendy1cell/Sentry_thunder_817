#include <iostream>

#include <pcl/io/pcd_io.h>

#include <shinji/utility.hpp>

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: shinji_fpfh_fixture INPUT_PCD OUTPUT_PCD\n";
    return 2;
  }

  pcl::PointCloud<shinji::PointT>::Ptr cloud(
      new pcl::PointCloud<shinji::PointT>());
  if (pcl::io::loadPCDFile(argv[1], *cloud) != 0 || cloud->empty()) {
    std::cerr << "failed to load non-empty input cloud: " << argv[1] << "\n";
    return 1;
  }

  const auto features = shinji::extract_features(cloud, 0.5, 1.0, 12);
  if (features->size() != cloud->size()) {
    std::cerr << "feature count does not match input cloud\n";
    return 1;
  }
  if (pcl::io::savePCDFileBinary(argv[2], *features) != 0) {
    std::cerr << "failed to write feature cloud: " << argv[2] << "\n";
    return 1;
  }
  return 0;
}
