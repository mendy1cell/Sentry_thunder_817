#include <shinji/shinji.hpp>

#include <chrono>
#include <cstdlib>
#include <thread>

namespace shinji {
#ifdef SHINJI_TEST_QUERY_DELAY_MS
#error "SHINJI_TEST_QUERY_DELAY_MS is an environment variable name; the compile definition is SHINJI_TEST_QUERY_HOOK"
#endif

namespace {
#ifdef SHINJI_TEST_QUERY_HOOK
int test_query_delay_ms() {
  static const int delay = [] {
    const char* value = std::getenv("SHINJI_TEST_QUERY_DELAY_MS");
    return value ? std::max(0, std::atoi(value)) : 0;
  }();
  return delay;
}
#endif
}  // namespace

void Shinji::initialize(const std::string& config_file) {
  config = std::make_shared<shinji::ConfigServer>();
  config->load(config_file);

  configure_logging(config->logging);

  logger = create_module_logger("shinji", config->logging);

  globalmap = std::make_shared<shinji::GlobalmapServer>(config->common.globalmap_directory);
  globalmap->load(config->common.globalmap_origin, "origin");
  globalmap->load(config->common.globalmap_filtered, "filtered");
  globalmap->load(config->common.globalmap_features, "features");

  if (globalmap->origin()->empty() || globalmap->filtered()->empty() ||
      globalmap->features()->empty()) {
    throw std::runtime_error(
        "prior global map is empty: refusing to start (check globalmap_directory)");
  }

  if (config->teaser.cost_estimation_method == "Voxels") {
    evaluater = std::make_unique<MatchingCostEvaluaterVoxels>();
  } else if (config->teaser.cost_estimation_method == "Flann") {
    evaluater = std::make_unique<MatchingCostEvaluaterFlann>();
  }

  source_frames.set_capacity(config->common.circular_buffer_capacity);
  cropbox.setNegative(config->cropbox.negative);
  cropbox.setMin(config->cropbox.min);
  cropbox.setMax(config->cropbox.max);

  static_extractor = std::make_unique<shinji::StaticPointExtractor>(config->static_extractor);

  setup_globalmap();
}

void Shinji::setup_globalmap() {
  const auto& origin = globalmap->origin();
  const auto& filtered = globalmap->filtered();
  const auto& features = globalmap->features();

  if (filtered->size() != features->size()) {
    throw std::runtime_error("filtered and features size mismatch");
  }

  target_cloud = std::make_unique<teaser::PointCloud>();
  target_features = std::make_unique<teaser::FPFHCloud>();
  target_cloud->reserve(filtered->size());
  target_features->reserve(features->size());

  for (int i = 0; i < filtered->size(); i++) {
    target_cloud->push_back({filtered->at(i).x, filtered->at(i).y, filtered->at(i).z});
    target_features->push_back(features->at(i));
  }

  evaluater->setup_target(filtered, config->teaser.max_correspondence_distance);

  logger->info("TEASER Initialized.");

  const auto& target_origin = origin;
  // Downsample points and convert into pcl::PointCloud<pcl::PointCovariance>.
  target_covariance = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<PointT>, pcl::PointCloud<pcl::PointCovariance>>(*target_origin, config->gicp.voxel_resolution);
  small_gicp::estimate_covariances_omp(*target_covariance, config->gicp.num_neighbors, config->gicp.num_threads);

  // Create KdTree for target.
  target_tree.reset(new small_gicp::KdTree<pcl::PointCloud<CovarianceT>>(target_covariance, small_gicp::KdTreeBuilderOMP(config->gicp.num_threads)));
  gicp_align.reduction.num_threads = config->gicp.num_threads;
  gicp_align.rejector.max_dist_sq = 1.0;

  logger->info("GICP Initialized.");
}

void Shinji::insert_frame(const Eigen::Isometry3d& pose, const pcl::PointCloud<PointT>::Ptr& cloud) {
  if (!cloud || cloud->empty()) {
    logger->warn("Attempted to insert an empty pointcloud frame. Ignoring.");
    return;
  }

  try {
    std::unique_lock<std::mutex> lock(source_frames_mutex, std::try_to_lock);
    if (!lock.owns_lock()) {
      logger->info("Failed to acquire lock on source_frames_mutex");
      return;
    }
    source_frames.push_back(AlignFrame(pose, cloud));
#ifdef SHINJI_TEST_QUERY_HOOK
    test_frames_inserted.fetch_add(1, std::memory_order_relaxed);
#endif
  } catch (const std::exception& e) {
    logger->error("Failed to insert frame: {}", e.what());
  }
}

ResultT<AlignResult> Shinji::try_request() {
  std::unique_lock<std::mutex> lock(query_mutex, std::try_to_lock);
  if (!lock.owns_lock()) {
    logger->warn("Another alignment is running, skip this request!");
    return ResultT<AlignResult>::failure(ErrorCode::TRY_LOCK_FAILED, "");
  }

#ifdef SHINJI_TEST_QUERY_HOOK
  test_queries_started.fetch_add(1, std::memory_order_relaxed);
  if (const int delay_ms = test_query_delay_ms(); delay_ms > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
  }
#endif

  auto result = query_locked();

#ifdef SHINJI_TEST_QUERY_HOOK
  test_queries_finished.fetch_add(1, std::memory_order_relaxed);
#endif
  return result;
}

ResultT<AlignResult> Shinji::query_locked() {
  using ClockT = std::chrono::steady_clock;

  std::vector<AlignFrame> frames;
  {
    std::lock_guard<std::mutex> lock(source_frames_mutex);
    if (source_frames.empty()) {
      logger->warn("No source frames available!");
      return ResultT<AlignResult>::failure(ErrorCode::OTHERS, "");
    }

    size_t n_needed = std::max(
      config->teaser.enable ? static_cast<size_t>(config->teaser.source_frames) : 0,
      config->gicp.enable ? static_cast<size_t>(config->gicp.source_frames) : 0);
    size_t n = std::min(source_frames.size(), n_needed);

    frames.reserve(n);
    for (auto it = source_frames.rbegin(); it != source_frames.rbegin() + n; ++it) {
      frames.push_back(*it);
    }
    source_frames.clear();
  }

  const auto t0 = ClockT::now();

  pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
  if (config->static_extractor.enable && frames.size() >= 2) {
    cloud = static_extractor->extract(frames);
    logger->info("Static extraction: {} frames -> {} points", frames.size(), cloud->size());
  } else {
    const Eigen::Isometry3d ref_inv = frames.front().pose.inverse();
    for (const auto& f : frames) {
      if (!f.cloud || f.cloud->empty()) continue;
      pcl::PointCloud<PointT> tmp;
      pcl::transformPointCloud(*f.cloud, tmp, (ref_inv * f.pose).cast<float>());
      *cloud += tmp;
    }
    logger->info("Frame merge (no static extraction): {} points", cloud->size());
  }

  if (config->cropbox.enable) {
    cropbox.setInputCloud(cloud);
    cropbox.filter(*cloud);
  }

  if (cloud->empty()) {
    logger->warn("Empty cloud after processing!");
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_POINTCLOUD, "empty cloud");
  }

  auto cache_result = AlignResult();
  Eigen::Isometry3d initial_guess = Eigen::Isometry3d::Identity();

  if (config->teaser.enable) {
    auto coarse_cloud = voxelgrid_sampling(cloud, config->teaser.voxel_resolution);
    auto coarse_result = coarse_align(coarse_cloud);
    if (coarse_result) {
      cache_result = coarse_result.data;
      initial_guess = coarse_result.data.pose;

      const auto& pose = coarse_result.data.pose;
      Eigen::Quaterniond quat(pose.rotation());
      logger->info("--- Coarse Alignment Result ---");
      logger->info("Trans : {:.3f} {:.3f} {:.3f}", pose.translation().x(), pose.translation().y(), pose.translation().z());
      logger->info("Quat  : {:.3f} {:.3f} {:.3f} {:.3f}", quat.x(), quat.y(), quat.z(), quat.w());
      logger->info("Error : {:.3f}", coarse_result.data.error);
      logger->info("Inlier: {:.3f}", coarse_result.data.inlier_fraction);
    } else {
      logger->warn("Coarse alignment failed! {}", coarse_result.message);
      return coarse_result;
    }
  }

  const auto t1 = ClockT::now();

  if (config->gicp.enable) {
    auto fine_cloud = voxelgrid_sampling(cloud, config->gicp.voxel_resolution);
    auto fine_result = fine_align(fine_cloud, initial_guess);
    if (fine_result) {
      cache_result = fine_result.data;

      const auto& pose = fine_result.data.pose;
      Eigen::Quaterniond quat(pose.rotation());
      logger->info("--- Fine Alignment Result ---");
      logger->info("Trans : {:.3f} {:.3f} {:.3f}", pose.translation().x(), pose.translation().y(), pose.translation().z());
      logger->info("Quat  : {:.3f} {:.3f} {:.3f} {:.3f}", quat.x(), quat.y(), quat.z(), quat.w());
      logger->info("Error : {:.3f}", fine_result.data.error);
      logger->info("Inlier: {:.3f}", fine_result.data.inlier_fraction);
    } else {
      logger->warn("Fine alignment failed! {}", fine_result.message);
      return fine_result;
    }
  }

  const auto t2 = ClockT::now();
  {
    const auto coarse_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
    const auto fine_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count();
    const auto total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t0).count();
    logger->info("Timing: coarse={}, fine={}, total={}", coarse_ms, fine_ms, total_ms);
  }

  return ResultT<AlignResult>::success(std::move(cache_result));
}

ResultT<AlignResult> Shinji::guess_verify(const pcl::PointCloud<PointT>::ConstPtr& cloud) {
  if (!cloud || cloud->empty()) {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_POINTCLOUD, "empty cloud4guess_verify");
  }

  pcl::PointCloud<PointT>::Ptr filtered = voxelgrid_sampling(cloud, config->initial_guess.voxel_resolution);

  const auto& r = config->initial_guess.rotation;
  const auto& t = config->initial_guess.translation;
  auto initial_guess = Eigen::Isometry3d::Identity();
  initial_guess.linear() = Eigen::Quaterniond(r.w(), r.x(), r.y(), r.z()).toRotationMatrix();
  initial_guess.translation() = Eigen::Vector3d(t.x(), t.y(), t.z());

  Eigen::Matrix4f transformation = initial_guess.matrix().cast<float>();

  double error{};
  double inlier_fraction{};
  evaluater->estimate_matching_cost(filtered, transformation, error, inlier_fraction);

  if (inlier_fraction > config->initial_guess.inlier_fraction_threshold) {
    auto verify_result = AlignResult(error, inlier_fraction, initial_guess);
    return ResultT<AlignResult>::success(std::move(verify_result));
  } else {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_INLIER_FRACTION, "inliers->" + std::to_string(inlier_fraction));
  }
}

ResultT<AlignResult> Shinji::coarse_align(const pcl::PointCloud<PointT>::ConstPtr& cloud) {
  if (!cloud || cloud->empty()) {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_POINTCLOUD, "empty cloud4coarse_align");
  }

  Eigen::Vector4d source_centroid;
  pcl::PointCloud<PointT>::Ptr centered(new pcl::PointCloud<PointT>());
  if (config->common.centered) {
    pcl::compute3DCentroid(*cloud, source_centroid);
    pcl::demeanPointCloud(*cloud, source_centroid, *centered);
    logger->info("Source centroid: ({:.3f}, {:.3f}, {:.3f})", source_centroid.x(), source_centroid.y(), source_centroid.z());
  }

  const pcl::PointCloud<PointT>::ConstPtr& source_origin = config->common.centered ? centered : cloud;
  pcl::PointCloud<PointT>::Ptr filtered = voxelgrid_sampling(source_origin, config->teaser.voxel_resolution);
  logger->info("cloud4coarse_align size: {}", filtered->size());

  if (config->logging.enable) {
    savePCDBinary(filtered, "coarse", config->logging.pcd_saving_path);
  }

  pcl::PointCloud<FeatureT>::Ptr features = extract_features(filtered, config->fpfh.normal_estimation_radius, config->fpfh.search_radius, config->fpfh.num_threads);

  if (filtered->size() != features->size()) {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_POINTCLOUD, "filtered and features mismatch");
  }

  source_cloud = std::make_unique<teaser::PointCloud>();
  source_features = std::make_unique<teaser::FPFHCloud>();
  source_cloud->reserve(filtered->size());
  source_features->reserve(features->size());

  for (int i = 0; i < filtered->size(); i++) {
    source_cloud->push_back({filtered->at(i).x, filtered->at(i).y, filtered->at(i).z});
    source_features->push_back(features->at(i));
  }

  teaser::Matcher matcher;
  auto correspondences = matcher.calculateCorrespondences(
    *source_cloud,
    *target_cloud,
    *source_features,
    *target_features,
    false,
    config->teaser.cross_check,
    config->teaser.tuple_test,
    config->teaser.tuple_scale);

  teaser::RobustRegistrationSolver::Params params;
  params.noise_bound = config->teaser.noise_bound;
  params.cbar2 = config->teaser.cbar2;
  params.estimate_scaling = false;
  params.rotation_max_iterations = config->teaser.rotation_max_iterations;
  params.rotation_gnc_factor = config->teaser.rotation_gnc_factor;
  params.rotation_estimation_algorithm = teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
  params.rotation_cost_threshold = config->teaser.rotation_cost_threshold;

  teaser::RobustRegistrationSolver solver(params);
  solver.solve(*source_cloud, *target_cloud, correspondences);

  auto solution = solver.getSolution();

  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  pose.linear() = solution.rotation;
  pose.translation() = solution.translation;

  Eigen::Matrix4f transformation = pose.matrix().cast<float>();

  double error{};
  double inlier_fraction{};
  evaluater->estimate_matching_cost(filtered, transformation, error, inlier_fraction);

  if (inlier_fraction < config->teaser.inlier_fraction_threshold) {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_INLIER_FRACTION, "inliers->" + std::to_string(inlier_fraction));
  }

  if (config->common.centered) {
    pose.translation() += config->common.centroid.head<3>();
    pose.translation() -= source_centroid.head<3>();
  }

  auto result = AlignResult(error, inlier_fraction, pose);
  return ResultT<AlignResult>::success(std::move(result));
}

ResultT<AlignResult> Shinji::fine_align(const pcl::PointCloud<PointT>::ConstPtr& cloud, const Eigen::Isometry3d& initial_guess) {
  if (!cloud || cloud->empty()) {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_POINTCLOUD, "empty cloud4fine_align");
  }

  if (config->logging.enable) {
    pcl::PointCloud<PointT>::Ptr filtered = voxelgrid_sampling(cloud, config->gicp.voxel_resolution);
    savePCDBinary(filtered, "fine", config->logging.pcd_saving_path);
  }

  const auto& source_origin = cloud;

  // Downsample points and convert into pcl::PointCloud<pcl::PointCovariance>.
  source_covariance = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<PointT>, pcl::PointCloud<CovarianceT>>(*source_origin, config->gicp.voxel_resolution);
  small_gicp::estimate_covariances_omp(*source_covariance, config->gicp.num_neighbors, config->gicp.num_threads);
  logger->info("cloud4fine_align size: {}", source_covariance->size());

  auto solution = gicp_align.align(*target_covariance, *source_covariance, *target_tree, initial_guess);

  double error = solution.error;
  double inlier_fraction = solution.num_inliers / static_cast<double>(source_covariance->size());
  Eigen::Isometry3d pose(solution.T_target_source.matrix().cast<double>());

  if (inlier_fraction < config->gicp.inlier_fraction_threshold) {
    return ResultT<AlignResult>::failure(ErrorCode::INVALID_INLIER_FRACTION, "inliers->" + std::to_string(inlier_fraction));
  }

  auto result = AlignResult(error, inlier_fraction, pose);
  return ResultT<AlignResult>::success(std::move(result));
}

}  // namespace shinji