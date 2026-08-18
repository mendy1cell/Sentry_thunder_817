#pragma once
#include <atomic>
#include <boost/circular_buffer.hpp>

#include <teaser/matcher.h>
#include <teaser/registration.h>

#include <shinji/config_server.hpp>
#include <shinji/globalmap_server.hpp>
#include <shinji/matching_cost_evaluater.hpp>
#include <shinji/logging.hpp>
#include <shinji/utility.hpp>

namespace shinji {
class Shinji {
public:
  Shinji() = default;
  ~Shinji() = default;

  void initialize(const std::string& config_file);
  void insert_frame(const Eigen::Isometry3d& pose, const pcl::PointCloud<PointT>::Ptr& cloud);
  ResultT<AlignResult> try_request();
  std::shared_ptr<const shinji::ConfigServer> config_server() const { return config; }

#ifdef SHINJI_TEST_QUERY_HOOK
  // Test-only observability seam (compiled only when SHINJI_TEST_QUERY_HOOK is
  // defined, i.e. in test builds). Deterministic in-flight detection for the
  // query lifetime tests: counters advance inside try_request() while
  // query_mutex is held; a per-query delay is read once from the
  // SHINJI_TEST_QUERY_DELAY_MS environment variable (unset/0 => no delay).
  std::atomic<int> test_queries_started{0};
  std::atomic<int> test_queries_finished{0};
  std::atomic<int> test_frames_inserted{0};
#endif

private:
  void setup_globalmap();
  ResultT<AlignResult> guess_verify(const pcl::PointCloud<PointT>::ConstPtr& cloud);
  ResultT<AlignResult> coarse_align(const pcl::PointCloud<PointT>::ConstPtr& cloud);
  ResultT<AlignResult> fine_align(const pcl::PointCloud<PointT>::ConstPtr& cloud, const Eigen::Isometry3d& initial_guess);
  // Caller must hold query_mutex (single-lock contract: exactly one layer,
  // try_request(), acquires it).
  ResultT<AlignResult> query_locked();

private:
  std::unique_ptr<teaser::PointCloud> target_cloud;
  std::unique_ptr<teaser::PointCloud> source_cloud;
  std::unique_ptr<teaser::FPFHCloud> target_features;
  std::unique_ptr<teaser::FPFHCloud> source_features;
  std::unique_ptr<shinji::MatchingCostEvaluater> evaluater;

  pcl::PointCloud<CovarianceT>::Ptr target_covariance;
  pcl::PointCloud<CovarianceT>::Ptr source_covariance;
  small_gicp::KdTree<pcl::PointCloud<CovarianceT>>::Ptr target_tree;
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> gicp_align;

  std::mutex source_frames_mutex;
  boost::circular_buffer<shinji::AlignFrame> source_frames;
  pcl::CropBox<PointT> cropbox;

  std::shared_ptr<shinji::ConfigServer> config;
  std::shared_ptr<shinji::GlobalmapServer> globalmap;
  std::unique_ptr<shinji::StaticPointExtractor> static_extractor;

  std::mutex query_mutex;
  std::shared_ptr<spdlog::logger> logger;
};

}  // namespace shinji
