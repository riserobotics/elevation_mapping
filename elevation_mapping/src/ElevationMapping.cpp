/*
 * ElevationMapping.cpp
 *
 *  Created on: Nov 12, 2013
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#include <cmath>
#include <memory>
#include <string>
#include <cassert>
#include <sstream> // For debugging only

#include <grid_map_msgs/msg/grid_map.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <boost/bind/bind.hpp>
#include <boost/thread/recursive_mutex.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <kindr/Core>
#include <kindr_ros/kindr_ros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "elevation_mapping/ElevationMap.hpp"
#include "elevation_mapping/ElevationMapping.hpp"
#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"
#include "elevation_mapping/sensor_processors/LaserSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/PerfectSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StereoSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StructuredLightSensorProcessor.hpp"

using namespace boost::placeholders;

namespace elevation_mapping {

ElevationMapping::ElevationMapping(const rclcpp::NodeOptions & options)
    : rclcpp::Node("elevation_mapping", options),
    inputSources_(this),
    tfBuffer_(this->get_clock()),
    transformListener_(tfBuffer_),
    map_(this),
    robotMotionMapUpdater_(this),
    receivedFirstMatchingPointcloudAndPose_(false) {
#ifndef NDEBUG
  // Print a warning if built in debug.
  RCLCPP_WARN(this->get_logger(), 
    "CMake Build Type is 'Debug'. Change to 'Release' for better performance."
  );
#endif
  RCLCPP_INFO(this->get_logger(), "Elevation mapping node started.");
  
  declareParameters();
  map_.initialise(); // Initialisation is seperate from constructor as it uses ROS parameters

  readParameters();
  setupSubscribers();
  setupServices();
  setupTimers();

  initialize();

  lastPointCloudUpdateTime_ = this->now();

  RCLCPP_INFO(this->get_logger(), "Successfully launched node.");

  //map_.getRawGridMap()["elevation"].setConstant(3.0);
  //std::stringstream ss;
  //ss << map_.getRawGridMap()["elevation"];
  //RCLCPP_INFO(this->get_logger(),"After setting constant map:\n%s", ss.str().c_str());
}

void ElevationMapping::setupSubscribers() {  // TODO Handle deprecated point_cloud_topic and input_sources configuration.
  auto [parameters, parameterGuard]{parameters_.getDataToWrite()};
  const bool configuredInputSources = inputSources_.configure();
  bool hasDeprecatedPointcloudTopic = this->has_parameter("point_cloud_topic");
  if (hasDeprecatedPointcloudTopic) {
    RCLCPP_WARN(this->get_logger(), "Parameter 'point_cloud_topic' is deprecated, please use 'input_sources' instead.");
  }
  if (!configuredInputSources && hasDeprecatedPointcloudTopic) {
    pointCloudSubscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        parameters.pointCloudTopic_, 1, [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) { this->pointCloudCallback(msg, true, sensorProcessor_); });
  }
  if (configuredInputSources) {
    inputSources_.registerCallbacks(
    *this, std::pair<const char*, void (ElevationMapping::*)(sensor_msgs::msg::PointCloud2::ConstSharedPtr, bool, const SensorProcessorBase::Ptr&)>{
        "pointcloud", &ElevationMapping::pointCloudCallback});
  }

  if (!parameters.robotPoseTopic_.empty()) {
    robotPoseSubscriber_.subscribe(this, parameters.robotPoseTopic_, rclcpp::QoS(1).get_rmw_qos_profile());
    robotPoseCache_.connectInput(robotPoseSubscriber_);
    robotPoseCache_.setCacheSize(parameters.robotPoseCacheSize_);
  } 
  else if (!parameters.robotOdomTopic_.empty()) {
    robotOdomSubscriber_.subscribe(this, parameters.robotOdomTopic_, rclcpp::QoS(1).get_rmw_qos_profile());
    robotOdomCache_.connectInput(robotOdomSubscriber_);
    robotOdomCache_.setCacheSize(parameters.robotPoseCacheSize_);
  }
  else {
    parameters.ignoreRobotMotionUpdates_ = true;
  }
}

void ElevationMapping::setupServices() {
  const Parameters parameters{parameters_.getData()};
  // Multi-threading for fusion.
  fusionTriggerService_ = this->create_service<std_srvs::srv::Empty>("trigger_fusion",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req, std::shared_ptr<std_srvs::srv::Empty::Response> res) {
          fuseEntireMapServiceCallback(req, res);});

  fusedSubmapService_ = this->create_service<grid_map_msgs::srv::GetGridMap>("get_submap",
      [this](const std::shared_ptr<grid_map_msgs::srv::GetGridMap::Request> req, std::shared_ptr<grid_map_msgs::srv::GetGridMap::Response> res) {
          getFusedSubmapServiceCallback(req, res);});

  rawSubmapService_ = this->create_service<grid_map_msgs::srv::GetGridMap>("get_raw_submap",
      [this](const std::shared_ptr<grid_map_msgs::srv::GetGridMap::Request> req, std::shared_ptr<grid_map_msgs::srv::GetGridMap::Response> res) {
          getRawSubmapServiceCallback(req, res);});

  clearMapService_ = this->create_service<std_srvs::srv::Empty>("clear_map",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req, std::shared_ptr<std_srvs::srv::Empty::Response> res) {
          ElevationMapping::clearMapServiceCallback(req, res);});

  enableUpdatesService_ = this->create_service<std_srvs::srv::Empty>("enable_updates",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req, std::shared_ptr<std_srvs::srv::Empty::Response> res) {
          ElevationMapping::enableUpdatesServiceCallback(req, res);});

  disableUpdatesService_ = this->create_service<std_srvs::srv::Empty>("disable_updates",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req, std::shared_ptr<std_srvs::srv::Empty::Response> res) {
          ElevationMapping::disableUpdatesServiceCallback(req, res);});

  maskedReplaceService_ = this->create_service<grid_map_msgs::srv::SetGridMap>("masked_replace",
      [this](const std::shared_ptr<grid_map_msgs::srv::SetGridMap::Request> req, std::shared_ptr<grid_map_msgs::srv::SetGridMap::Response> res) {
          ElevationMapping::maskedReplaceServiceCallback(req, res);});

  saveMapService_ = this->create_service<grid_map_msgs::srv::ProcessFile>("save_map",
      [this](const std::shared_ptr<grid_map_msgs::srv::ProcessFile::Request> req, std::shared_ptr<grid_map_msgs::srv::ProcessFile::Response> res) {
          ElevationMapping::saveMapServiceCallback(req, res);});

  loadMapService_ = this->create_service<grid_map_msgs::srv::ProcessFile>("load_map",
      [this](const std::shared_ptr<grid_map_msgs::srv::ProcessFile::Request> req, std::shared_ptr<grid_map_msgs::srv::ProcessFile::Response> res) {
          ElevationMapping::loadMapServiceCallback(req, res);});

  reloadParametersService_ = this->create_service<std_srvs::srv::Trigger>("reload_parameters",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          ElevationMapping::reloadParametersServiceCallback(req, res);});
}

void ElevationMapping::setupTimers() {
  const Parameters parameters{parameters_.getData()};
  ElevationMap::Parameters mapParameters{map_.parameters_.getData()};
  mapUpdateTimer_ = this->create_wall_timer(parameters.maxNoUpdateDuration_.to_chrono<std::chrono::nanoseconds>(), [this]() {
      this->mapUpdateTimerCallback();
      });

  if (parameters.fusedMapPublishTimerDuration_ > rclcpp::Duration::from_seconds(0.0)) {

    //ros::TimerOptions timerOptions = ros::TimerOptions(
    //    parameters.fusedMapPublishTimerDuration_, [this](auto&& PH1) { publishFusedMapCallback(PH1); }, &fusionServiceQueue_, false, false);
    //fusedMapPublishTimer_ = nodeHandle_.createTimer(timerOptions);
    RCLCPP_INFO(this->get_logger(), "Setting up fusedMapPublishTimer_.");
    fusedMapPublishTimer_ = rclcpp::create_timer(this, this->get_clock(), parameters.fusedMapPublishTimerDuration_.to_chrono<std::chrono::nanoseconds>(), [this]() {
        publishFusedMapCallback();});
    //fusedMapPublishTimer_->cancel();   // No autostart, only via start function call
  }

  // Multi-threading for visibility cleanup. Visibility clean-up does not help when continuous clean-up is enabled.
  if (mapParameters.enableVisibilityCleanup_ && parameters.visibilityCleanupTimerDuration_ > rclcpp::Duration::from_seconds(0.0) &&
      !mapParameters.enableContinuousCleanup_) {
    //ros::TimerOptions timerOptions = ros::TimerOptions(
    //    parameters.visibilityCleanupTimerDuration_, [this](auto&& PH1) { visibilityCleanupCallback(PH1); }, &visibilityCleanupQueue_, false,
    //    false);
    //visibilityCleanupTimer_ = nodeHandle_.createTimer(timerOptions);
    RCLCPP_INFO(this->get_logger(), "Setting up visibilityCleanupTimer_.");
    visibilityCleanupGroup_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    visibilityCleanupTimer_ = rclcpp::create_timer(this, this->get_clock(), parameters.visibilityCleanupTimerDuration_.to_chrono<std::chrono::nanoseconds>(), [this](){
        visibilityCleanupCallback();});
        //,
        //visibilityCleanupGroup_);
    //visibilityCleanupTimer_->cancel();  // No autostart
  }
}

/*ElevationMapping::~ElevationMapping() {
  // Shutdown all services.

  {  // Fusion Service Queue
    rawSubmapService_.shutdown();
    fusionTriggerService_.shutdown();
    fusedSubmapService_.shutdown();
    fusedMapPublishTimer_.stop();

    fusionServiceQueue_.disable();
    fusionServiceQueue_.clear();
  }

  {  // Visibility cleanup queue
    visibilityCleanupTimer_.stop();

    visibilityCleanupQueue_.disable();
    visibilityCleanupQueue_.clear();
  }

  node_.shutdown();

  // Join threads.
  if (fusionServiceThread_.joinable()) {
    fusionServiceThread_.join();
  }
  if (visibilityCleanupThread_.joinable()) {
    visibilityCleanupThread_.join();
  }
}*/

void ElevationMapping::declareParameters() {
  // Deprecated, replaced by input manager
  //if (!this->has_parameter("point_cloud_topic")) {
  //  this->declare_parameter<std::string>("point_cloud_topic", std::string("/points"));
  //}
  if (!this->has_parameter("robot_pose_with_covariance_topic")) {
    this->declare_parameter<std::string>("robot_pose_with_covariance_topic", std::string("/pose"));
  }
  if (!this->has_parameter("robot_odom_topic")) {
    this->declare_parameter<std::string>("robot_odom_topic", std::string(""));
  }
  if (!this->has_parameter("track_point_frame_id")) {
    this->declare_parameter<std::string>("track_point_frame_id", std::string("/robot"));
  }
  if (!this->has_parameter("track_point_x")) {
    this->declare_parameter<double>("track_point_x", 0.0);
  }
  if (!this->has_parameter("track_point_y")) {
    this->declare_parameter<double>("track_point_y", 0.0);
  }
  if (!this->has_parameter("track_point_z")) {
    this->declare_parameter<double>("track_point_z", 0.0);
  }
  if (!this->has_parameter("robot_pose_cache_size")) {
    this->declare_parameter<int64_t>("robot_pose_cache_size", 200);
  }
  if (!this->has_parameter("min_update_rate")) {
    this->declare_parameter<double>("min_update_rate", 2.0);
  }
  if (!this->has_parameter("time_tolerance")) {
    this->declare_parameter<double>("time_tolerance", 0.0);
  }
  if (!this->has_parameter("fused_map_publishing_rate")) {
    this->declare_parameter<double>("fused_map_publishing_rate", 1.0);
  }
  if (!this->has_parameter("visibility_cleanup_rate")) {
    this->declare_parameter<double>("visibility_cleanup_rate", 1.0);
  }

  if (!this->has_parameter("map_frame_id")) {
    this->declare_parameter<std::string>("map_frame_id", std::string("map"));
  }
  if (!this->has_parameter("length_in_x")) {
    this->declare_parameter<double>("length_in_x", 5);
  }
  if (!this->has_parameter("length_in_y")) {
    this->declare_parameter<double>("length_in_y", 5);
  }
  if (!this->has_parameter("position_x")) {
    this->declare_parameter<double>("position_x", 0.0);
  }
  if (!this->has_parameter("position_y")) {
    this->declare_parameter<double>("position_y", 0.0);
  }
  if (!this->has_parameter("resolution")) {
    this->declare_parameter<double>("resolution", 0.1);
  }

  if (!this->has_parameter("min_variance")) {
    this->declare_parameter<double>("min_variance", pow(0.003, 2));
  }
  if (!this->has_parameter("max_variance")) {
    this->declare_parameter<double>("max_variance", pow(0.03, 2));
  }
  if (!this->has_parameter("mahalanobis_distance_threshold")) {
    this->declare_parameter<double>("mahalanobis_distance_threshold", 2.5);
  }
  if (!this->has_parameter("multi_height_noise")) {
    this->declare_parameter<double>("multi_height_noise", pow(0.003, 2));
  }
  if (!this->has_parameter("min_horizontal_variance")) {
    this->declare_parameter<double>("min_horizontal_variance", pow(0.01 / 2.0, 2));
  }
  if (!this->has_parameter("max_horizontal_variance")) {
    this->declare_parameter<double>("max_horizontal_variance", 0.5);
  }
  if (!this->has_parameter("underlying_map_topic")) {
    this->declare_parameter<std::string>("underlying_map_topic", std::string());
  }
  if (!this->has_parameter("enable_visibility_cleanup")) {
    this->declare_parameter<bool>("enable_visibility_cleanup", true);
  }
  if (!this->has_parameter("enable_continuous_cleanup")) {
    this->declare_parameter<bool>("enable_continuous_cleanup", false);
  }
  if (!this->has_parameter("scanning_duration")) {
    this->declare_parameter<double>("scanning_duration", 1.0);
  }
  if (!this->has_parameter("increase_height_alpha")) {
    this->declare_parameter<double>("increase_height_alpha", 0.0);
  }
  if (!this->has_parameter("masked_replace_service_mask_layer_name")) {
    this->declare_parameter<std::string>("masked_replace_service_mask_layer_name", std::string("mask"));
  }

  if (!this->has_parameter("initialize_elevation_map")) {
    this->declare_parameter<bool>("initialize_elevation_map", false);
  }
  if (!this->has_parameter("initialization_method")) {
    this->declare_parameter<int64_t>("initialization_method", 0);
  }
  if (!this->has_parameter("length_in_x_init_submap")) {
    this->declare_parameter<double>("length_in_x_init_submap", 1.2);
  }
  if (!this->has_parameter("length_in_y_init_submap")) {
    this->declare_parameter<double>("length_in_y_init_submap", 1.8);
  }
  if (!this->has_parameter("init_submap_height_offset")) {
    this->declare_parameter<double>("init_submap_height_offset", 0.0);
  }
  if (!this->has_parameter("init_submap_variance")) {
    this->declare_parameter<double>("init_submap_variance", 0.01);
  }
  if (!this->has_parameter("target_frame_init_submap")) {
    this->declare_parameter<std::string>("target_frame_init_submap", std::string("/footprint"));
  }

  // Deprecated, use input_sources instead
  //this->declare_parameter<std::string>("sensor_processor/type", std::string("structured_light"));

  if (!this->has_parameter("robot_base_frame_id")) {
    this->declare_parameter<std::string>("robot_base_frame_id", std::string("/robot"));
  }

  if (!this->has_parameter("postprocessor_num_threads")) {
    this->declare_parameter<int64_t>("postprocessor_num_threads", 1);
  }

}

bool ElevationMapping::readParameters(bool reload) {
  // Using getDataToWrite gets a write-lock on the parameters thereby blocking all reading threads for the whole scope of this
  // readParameters, which is desired.
  auto [parameters, parametersGuard] = parameters_.getDataToWrite();
  auto [mapParameters, mapParametersGuard] = map_.parameters_.getDataToWrite();
  
  // pointCloudTopic is only declared if used in launch (via automatically_declare_parameters_from_overrides option)
  //parameters.pointCloudTopic_ = this->get_parameter("point_cloud_topic"); // deprecated, use input_sources
  //nodeHandle_.param("point_cloud_topic", parameters.pointCloudTopic_, std::string("/points"));
  
  this->get_parameter("robot_pose_with_covariance_topic", parameters.robotPoseTopic_);
  this->get_parameter("robot_odom_topic", parameters.robotOdomTopic_);
  parameters.usePoseTopic_ = parameters.robotOdomTopic_ == "" ? true : false;
  // If odom is used instead of pose, reset pose topic so it is not subscribed to
  if(!parameters.usePoseTopic_) {
    parameters.robotPoseTopic_ = std::string("");
  }
  
  this->get_parameter("track_point_frame_id", parameters.trackPointFrameId_);
  this->get_parameter("track_point_x", parameters.trackPoint_.x());
  this->get_parameter("track_point_y", parameters.trackPoint_.y());
  this->get_parameter("track_point_z", parameters.trackPoint_.z());

  this->get_parameter("robot_pose_cache_size", parameters.robotPoseCacheSize_);
  assert(parameters.robotPoseCacheSize_ >= 0);

  double minUpdateRate = this->get_parameter("min_update_rate").as_double();
  if (minUpdateRate == 0.0) {
    parameters.maxNoUpdateDuration_ = rclcpp::Duration::from_seconds(0.0);
    RCLCPP_WARN(this->get_logger(), "Rate for publishing the map is zero.");
  } else {
    parameters.maxNoUpdateDuration_ = rclcpp::Duration::from_seconds(1.0 / minUpdateRate);
  }
  assert(parameters.maxNoUpdateDuration_ > rclcpp::Duration::from_seconds(0.0));
  
  double timeTolerance = this->get_parameter("time_tolerance").as_double();
  parameters.timeTolerance_ = rclcpp::Duration::from_seconds(timeTolerance);

  double fusedMapPublishingRate = this->get_parameter("fused_map_publishing_rate").as_double();
  if (fusedMapPublishingRate == 0.0) {
    parameters.fusedMapPublishTimerDuration_ = rclcpp::Duration::from_seconds(0.0);
    RCLCPP_WARN(this->get_logger(),
      "Rate for publishing the fused map is zero."
      " The fused elevation map will not be published unless the service `triggerFusion` is called."
    );
  } else if (std::isinf(fusedMapPublishingRate)) {
    parameters.isContinuouslyFusing_ = true;
    parameters.fusedMapPublishTimerDuration_ = rclcpp::Duration::from_seconds(0.0);
  } else {
    parameters.fusedMapPublishTimerDuration_ = rclcpp::Duration::from_seconds(1.0 / fusedMapPublishingRate);
  }

  double visibilityCleanupRate = this->get_parameter("visibility_cleanup_rate").as_double();
  if (visibilityCleanupRate == 0.0) {
    parameters.visibilityCleanupTimerDuration_ = rclcpp::Duration::from_seconds(0.0);
    RCLCPP_WARN(this->get_logger(), "Rate for visibility cleanup is zero and therefore disabled.");
  } else {
    parameters.visibilityCleanupTimerDuration_ = rclcpp::Duration::from_seconds(1.0 / visibilityCleanupRate);
    mapParameters.visibilityCleanupDuration_ = 1.0 / visibilityCleanupRate;
  }

  // ElevationMap parameters. TODO Move this to the elevation map class.
  this->get_parameter("map_frame_id", parameters.mapFrameId_);

  grid_map::Length length;
  grid_map::Position position;
  double resolution{this->get_parameter("resolution").as_double()};
  this->get_parameter("length_in_x", length(0));
  this->get_parameter("length_in_y", length(1));
  this->get_parameter("position_x", position.x());
  this->get_parameter("position_y", position.y());
  

  if (!reload) {
    map_.setFrameId(parameters.mapFrameId_);
    map_.setGeometry(length, resolution, position);
  }

  this->get_parameter("min_variance", mapParameters.minVariance_);
  this->get_parameter("max_variance", mapParameters.maxVariance_);
  this->get_parameter("mahalanobis_distance_threshold", mapParameters.mahalanobisDistanceThreshold_);
  this->get_parameter("multi_height_noise", mapParameters.multiHeightNoise_);
  this->get_parameter("min_horizontal_variance", mapParameters.minHorizontalVariance_);
  this->get_parameter("max_horizontal_variance", mapParameters.maxHorizontalVariance_);
  this->get_parameter("underlying_map_topic", mapParameters.underlyingMapTopic_);
  this->get_parameter("enable_visibility_cleanup", mapParameters.enableVisibilityCleanup_);
  this->get_parameter("enable_continuous_cleanup", mapParameters.enableContinuousCleanup_);
  this->get_parameter("scanning_duration", mapParameters.scanningDuration_);
  this->get_parameter("increase_height_alpha", mapParameters.increaseHeightAlpha_);
  this->get_parameter("masked_replace_service_mask_layer_name", parameters.maskedReplaceServiceMaskLayerName_);

  // Settings for initializing elevation map
  this->get_parameter("initialize_elevation_map", parameters.initializeElevationMap_);
  this->get_parameter("initialization_method", parameters.initializationMethod_);
  this->get_parameter("length_in_x_init_submap", parameters.lengthInXInitSubmap_);
  this->get_parameter("length_in_y_init_submap", parameters.lengthInYInitSubmap_);
  this->get_parameter("init_submap_height_offset", parameters.initSubmapHeightOffset_);
  this->get_parameter("init_submap_variance", parameters.initSubmapVariance_);
  this->get_parameter("target_frame_init_submap", parameters.targetFrameInitSubmap_);
  
  // SensorProcessor parameters. Deprecated, use the sensorProcessor from within input sources instead!
  //std::string sensorType = this->get_parameter("sensor_processor/type").as_string();

  SensorProcessorBase::GeneralParameters generalSensorProcessorConfig{this->get_parameter("robot_base_frame_id").as_string(), parameters.mapFrameId_};
  
  /* Deprecated, implemented by input manager
  if (sensorType == "structured_light") {
    sensorProcessor_ = std::make_unique<StructuredLightSensorProcessor>(this, generalSensorProcessorConfig);
  } else if (sensorType == "stereo") {
    sensorProcessor_ = std::make_unique<StereoSensorProcessor>(this, generalSensorProcessorConfig);
  } else if (sensorType == "laser") {
    sensorProcessor_ = std::make_unique<LaserSensorProcessor>(this, generalSensorProcessorConfig);
  } else if (sensorType == "perfect") {
    sensorProcessor_ = std::make_unique<PerfectSensorProcessor>(this, generalSensorProcessorConfig);
  } else {
    RCLCPP_ERROR(this->get_logger(), "The sensor type %s is not available.", sensorType.c_str());
  }
  if (!sensorProcessor_->readParameters()) {
    return false;
  }*/
  if (!robotMotionMapUpdater_.readParameters()) {
    return false;
  }

  return true;
}

bool ElevationMapping::initialize() {
  RCLCPP_INFO(this->get_logger(), "Elevation mapping node initializing ... ");
  //fusionServiceThread_ = boost::thread(&ElevationMapping::runFusionServiceThread, this);
  //ros::Duration(1.0).sleep();  // Need this to get the TF caches fill up.
  resetMapUpdateTimer();
  if (fusedMapPublishTimer_) {
    fusedMapPublishTimer_->reset();
  } else {
    RCLCPP_ERROR(this->get_logger(), "fusedMapPublishTimer_ is not being initialised.");
  }
  //visibilityCleanupThread_ = boost::thread([this] { visibilityCleanupThread(); });
  if (visibilityCleanupTimer_) {
    visibilityCleanupTimer_->reset();
  } else {
    RCLCPP_ERROR(this->get_logger(), "visibilityCleanupTimer_ is not being initialised.");
  }
  initializeElevationMap();
  return true;
}

/*void ElevationMapping::runFusionServiceThread() {
  ros::Rate loopRate(20);

  while (nodeHandle_.ok()) {
    fusionServiceQueue_.callAvailable();

    // Sleep until the next execution.
    loopRate.sleep();
  }
}*/

/*void ElevationMapping::visibilityCleanupThread() {
  ros::Rate loopRate(20);

  while (nodeHandle_.ok()) {
    visibilityCleanupQueue_.callAvailable();

    // Sleep until the next execution.
    loopRate.sleep();
  }
}*/

void ElevationMapping::pointCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr pointCloudMsg, bool publishPointCloud,
                                          const SensorProcessorBase::Ptr& sensorProcessor_) {
  const Parameters parameters{parameters_.getData()};
  RCLCPP_DEBUG(this->get_logger(), "Processing data from: %s", pointCloudMsg->header.frame_id.c_str());
  if (!parameters.updatesEnabled_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Updating of elevation map is disabled. (Warning message is throttled, 10s.)");
    if (publishPointCloud) {
      map_.setTimestamp(this->now());
      map_.postprocessAndPublishRawElevationMap();
    }
    return;
  }

  // Check if point cloud has corresponding robot pose at the beginning
  if (!receivedFirstMatchingPointcloudAndPose_) {
    const double oldestPoseTime = parameters.usePoseTopic_ ? robotPoseCache_.getOldestTime().seconds() : robotOdomCache_.getOldestTime().seconds();
    const double currentPointCloudTime = pointCloudMsg->header.stamp.sec;

    if (currentPointCloudTime < oldestPoseTime) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "No corresponding point cloud and pose are found. Waiting for first match. (Warning message is throttled, 5s.)");
      return;
    } else {
      RCLCPP_INFO(this->get_logger(), "First corresponding point cloud and pose found, elevation mapping started. ");
      receivedFirstMatchingPointcloudAndPose_ = true;
    }
  }

  stopMapUpdateTimer();

  // Convert the sensor_msgs/PointCloud2 data to pcl/PointCloud.
  // TODO(max): Double check with http://wiki.ros.org/hydro/Migration
  pcl::PCLPointCloud2 pcl_pc;
  pcl_conversions::toPCL(*pointCloudMsg, pcl_pc);
  PointCloudType::Ptr pointCloud(new PointCloudType);
  pcl::fromPCLPointCloud2(pcl_pc, *pointCloud);
  lastPointCloudUpdateTime_ = rclcpp::Time(1000 * pointCloud->header.stamp, this->get_clock()->get_clock_type());

  RCLCPP_DEBUG(this->get_logger(), "ElevationMap received a point cloud (%i points) for elevation mapping.", static_cast<int>(pointCloud->size()));

  // Get robot pose covariance matrix at timestamp of point cloud.
  Eigen::Matrix<double, 6, 6> robotPoseCovariance;
  robotPoseCovariance.setZero();
  if (!parameters.ignoreRobotMotionUpdates_ && parameters.usePoseTopic_) {
    std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped const> poseMessage =
        robotPoseCache_.getElemBeforeTime(lastPointCloudUpdateTime_);
    if (!poseMessage) {
      // Tell the user that either for the timestamp no pose is available or that the buffer is possibly empty
      if (robotPoseCache_.getOldestTime().seconds() > lastPointCloudUpdateTime_.seconds()) {
        RCLCPP_ERROR(this->get_logger(), "The oldest pose available is at %f, requested pose at %f", robotPoseCache_.getOldestTime().seconds(),
                  lastPointCloudUpdateTime_.seconds());
      } else {
        RCLCPP_ERROR(this->get_logger(), "Could not get pose information from robot for time %f. Buffer empty?", lastPointCloudUpdateTime_.seconds());
      }
      return;
    }
    robotPoseCovariance = Eigen::Map<const Eigen::MatrixXd>(poseMessage->pose.covariance.data(), 6, 6);
  }
  // Same as above but for Odom. TODO(): maybe extract this as a function and use templates to remove duplicate code
  if (!parameters.ignoreRobotMotionUpdates_ && !parameters.usePoseTopic_) {
    std::shared_ptr<nav_msgs::msg::Odometry const> odomMessage =
        robotOdomCache_.getElemBeforeTime(lastPointCloudUpdateTime_);
    if (!odomMessage) {
      // Tell the user that either for the timestamp no pose is available or that the buffer is possibly empty
      if (robotOdomCache_.getOldestTime().seconds() > lastPointCloudUpdateTime_.seconds()) {
        RCLCPP_ERROR(this->get_logger(), "The oldest odom available is at %f, requested odom at %f", robotOdomCache_.getOldestTime().seconds(),
                  lastPointCloudUpdateTime_.seconds());
      } else {
        RCLCPP_ERROR(this->get_logger(), "Could not get odom information from robot for time %f. Buffer empty?", lastPointCloudUpdateTime_.seconds());
      }
      return;
    }
    robotPoseCovariance = Eigen::Map<const Eigen::MatrixXd>(odomMessage->pose.covariance.data(), 6, 6);
  }

  // Process point cloud.
  PointCloudType::Ptr pointCloudProcessed(new PointCloudType);
  Eigen::VectorXf measurementVariances;
  if (!sensorProcessor_->process(pointCloud, robotPoseCovariance, pointCloudProcessed, measurementVariances,
                                 pointCloudMsg->header.frame_id)) {
    if (!sensorProcessor_->isTfAvailableInBuffer()) {
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Waiting for tf transformation to be available. (Message is throttled, 10s.)");
      return;
    }
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Point cloud could not be processed. (Throttled 10s)");
    resetMapUpdateTimer();
    return;
  }

  boost::recursive_mutex::scoped_lock scopedLock(map_.getRawDataMutex());

  // Update map location.
  updateMapLocation();

  // Update map from motion prediction.
  if (!updatePrediction(lastPointCloudUpdateTime_)) {
    RCLCPP_ERROR(this->get_logger(), "Updating process noise failed.");
    resetMapUpdateTimer();
    return;
  }

  ElevationMap::Parameters mapParameters{map_.parameters_.getData()};

  // Clear the map if continuous clean-up was enabled.
  if (mapParameters.enableContinuousCleanup_) {
    RCLCPP_DEBUG(this->get_logger(), "Clearing elevation map before adding new point cloud.");
    map_.clear();
  }

  // Add point cloud to elevation map.
  // RISE-Niklas: point addition to map has been checked and is correct
  RCLCPP_DEBUG(this->get_logger(), "Attempting to add pointcloud of size %d to map.", static_cast<int>(pointCloudProcessed->size()));
  if (!map_.add(pointCloudProcessed, measurementVariances, lastPointCloudUpdateTime_,
                Eigen::Affine3d(sensorProcessor_->transformationSensorToMap_))) {
    RCLCPP_ERROR(this->get_logger(), "Adding point cloud to elevation map failed.");
    resetMapUpdateTimer();
    return;
  }


  if (publishPointCloud) {
    // Publish elevation map.
    map_.postprocessAndPublishRawElevationMap();
    if (isFusingEnabled()) {
      map_.fuseAll();
      map_.publishFusedElevationMap();
    }
  }

  resetMapUpdateTimer();
}

void ElevationMapping::mapUpdateTimerCallback() {
  const Parameters parameters{parameters_.getData()};
  if (!parameters.updatesEnabled_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Updating of elevation map is disabled. (Warning message is throttled, 10s.)");
    map_.setTimestamp(this->now());
    map_.postprocessAndPublishRawElevationMap();
    return;
  }

  rclcpp::Time time = this->now();
  if ((time - lastPointCloudUpdateTime_) <= parameters.maxNoUpdateDuration_) {  // there were updates from sensordata, no need to force an update.
    RCLCPP_DEBUG(this->get_logger(), "mapUpdateTimerCallback skipped, as map was updated %f seconds ago.", (time - lastPointCloudUpdateTime_).seconds());
    return;
  }
  RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Elevation map is updated without data from the sensor. (Warning message is throttled, 5s.)");

  boost::recursive_mutex::scoped_lock scopedLock(map_.getRawDataMutex());

  stopMapUpdateTimer();

  // Update map from motion prediction.
  if (!updatePrediction(time)) {
    RCLCPP_ERROR(this->get_logger(), "Updating process noise failed.");
    resetMapUpdateTimer();
    return;
  }

  // Publish elevation map.
  map_.postprocessAndPublishRawElevationMap();
  if (isFusingEnabled()) {
    map_.fuseAll();
    map_.publishFusedElevationMap();
  }

  resetMapUpdateTimer();
}

void ElevationMapping::publishFusedMapCallback() {
  if (!map_.hasFusedMapSubscribers()) {
    return;
  }
  RCLCPP_DEBUG(this->get_logger(), "Elevation map is fused and published from timer.");
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseAll();
  map_.publishFusedElevationMap();
}

void ElevationMapping::visibilityCleanupCallback() {
  RCLCPP_DEBUG(this->get_logger(), "Elevation map is running visibility cleanup.");
  // Copy constructors for thread-safety.
  map_.visibilityCleanup(rclcpp::Time(lastPointCloudUpdateTime_, this->get_clock()->get_clock_type()));
}

bool ElevationMapping::fuseEntireMapServiceCallback(std::shared_ptr<std_srvs::srv::Empty::Request> /*unused*/, std::shared_ptr<std_srvs::srv::Empty::Response> /*unused*/) {
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseAll();
  map_.publishFusedElevationMap();
  return true;
}

bool ElevationMapping::isFusingEnabled() {
  const Parameters parameters{parameters_.getData()};
  return parameters.isContinuouslyFusing_ && map_.hasFusedMapSubscribers();
}

bool ElevationMapping::updatePrediction(const rclcpp::Time& time) {
  const Parameters parameters{parameters_.getData()};
  if (parameters.ignoreRobotMotionUpdates_) {
    return true;
  }

  RCLCPP_DEBUG(this->get_logger(), "Updating map with latest prediction from time %f, for proceeding at time %f.",
              parameters.usePoseTopic_ ? robotPoseCache_.getLatestTime().seconds() : robotOdomCache_.getLatestTime().seconds(),time.seconds());

  if (time + parameters.timeTolerance_ < map_.getTimeOfLastUpdate(this->get_clock()->get_clock_type())) {
    RCLCPP_ERROR(this->get_logger(), "Requested update with time stamp %f, but time of last update was %f.", time.seconds(), map_.getTimeOfLastUpdate(this->get_clock()->get_clock_type()).seconds());
    return false;
  } else if (time < map_.getTimeOfLastUpdate(this->get_clock()->get_clock_type())) {
    RCLCPP_DEBUG(this->get_logger(), "Requested update with time stamp %f, but time of last update was %f. Ignoring update.", time.seconds(),
              map_.getTimeOfLastUpdate(this->get_clock()->get_clock_type()).seconds());
    return true;
  }

  // Get robot pose at requested time.
  const geometry_msgs::msg::PoseWithCovariance * pose = nullptr;
  if (parameters.usePoseTopic_) {
    std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped const> poseMessage = robotPoseCache_.getElemBeforeTime(time);
    if (!poseMessage) {
      // Tell the user that either for the timestamp no pose is available or that the buffer is possibly empty
      if (robotPoseCache_.getOldestTime().seconds() > lastPointCloudUpdateTime_.seconds()) {
        RCLCPP_ERROR(this->get_logger(), "The oldest pose available is at %f, requested pose at %f", robotPoseCache_.getOldestTime().seconds(),
                  lastPointCloudUpdateTime_.seconds());
      } else {
        RCLCPP_ERROR(this->get_logger(), "Could not get pose information from robot for time %f. Buffer empty?", lastPointCloudUpdateTime_.seconds());
      }
      return false;
    }
    pose = &(poseMessage->pose);
  }
  else {
    std::shared_ptr<nav_msgs::msg::Odometry const> odomMessage = robotOdomCache_.getElemBeforeTime(time);
    if (!odomMessage) {
      // Tell the user that either for the timestamp no odom is available or that the buffer is possibly empty
      if (robotOdomCache_.getOldestTime().seconds() > lastPointCloudUpdateTime_.seconds()) {
        RCLCPP_ERROR(this->get_logger(), "The oldest odom available is at %f, requested odom at %f", robotOdomCache_.getOldestTime().seconds(),
                  lastPointCloudUpdateTime_.seconds());
      } else {
        RCLCPP_ERROR(this->get_logger(), "Could not get odom information from robot for time %f. Buffer empty?", lastPointCloudUpdateTime_.seconds());
      }
      return false;
    }
    pose = &(odomMessage->pose);
  }

  kindr::HomTransformQuatD robotPose;
  kindr_ros::convertFromRosGeometryMsg(pose->pose, robotPose);
  // Covariance is stored in row-major in ROS: http://docs.ros.org/api/geometry_msgs/html/msg/PoseWithCovariance.html
  Eigen::Matrix<double, 6, 6> robotPoseCovariance =
      Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(pose->covariance.data(), 6, 6);

  // Compute map variance update from motion prediction.
  robotMotionMapUpdater_.update(map_, robotPose, robotPoseCovariance, time);

  return true;
}

bool ElevationMapping::updateMapLocation() {
  const Parameters parameters{parameters_.getData()};
  RCLCPP_DEBUG(this->get_logger(), "Elevation map is checked for relocalization.");

  geometry_msgs::msg::PointStamped trackPoint;
  trackPoint.header.frame_id = parameters.trackPointFrameId_;
  trackPoint.header.stamp = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
  kindr_ros::convertToRosGeometryMsg(parameters.trackPoint_, trackPoint.point);
  geometry_msgs::msg::PointStamped trackPointTransformed;

  try {
    trackPointTransformed = tfBuffer_.transform(trackPoint, map_.getFrameId());
  } catch (tf2::TransformException& ex) {
    RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
    return false;
  }

  kindr::Position3D position3d;
  kindr_ros::convertFromRosGeometryMsg(trackPointTransformed.point, position3d);
  grid_map::Position position = position3d.vector().head(2);
  map_.move(position);
  return true;
}

bool ElevationMapping::getFusedSubmapServiceCallback(std::shared_ptr<grid_map_msgs::srv::GetGridMap::Request> request,
                                                     std::shared_ptr<grid_map_msgs::srv::GetGridMap::Response> response) {
  grid_map::Position requestedSubmapPosition(request->position_x, request->position_y);
  grid_map::Length requestedSubmapLength(request->length_x, request->length_y);
  RCLCPP_DEBUG(this->get_logger(), "Elevation submap request: Position x=%f, y=%f, Length x=%f, y=%f.", requestedSubmapPosition.x(), requestedSubmapPosition.y(),
            requestedSubmapLength(0), requestedSubmapLength(1));
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseArea(requestedSubmapPosition, requestedSubmapLength);

  bool isSuccess{false};
  grid_map::GridMap subMap = map_.getFusedGridMap().getSubmap(requestedSubmapPosition, requestedSubmapLength, isSuccess);
  scopedLock.unlock();

  if (request->layers.empty()) {
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap);
  } else {
    std::vector<std::string> layers;
    for (const std::string& layer : request->layers) {
      layers.push_back(layer);
    }
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap);
  }

  RCLCPP_DEBUG(this->get_logger(), "Elevation submap responded with timestamp %f.", map_.getTimeOfLastFusion(this->get_clock()->get_clock_type()).seconds());
  return isSuccess;
}

bool ElevationMapping::getRawSubmapServiceCallback(std::shared_ptr<grid_map_msgs::srv::GetGridMap::Request> request,
                                                   std::shared_ptr<grid_map_msgs::srv::GetGridMap::Response> response) {
  grid_map::Position requestedSubmapPosition(request->position_x, request->position_y);
  grid_map::Length requestedSubmapLength(request->length_x, request->length_y);
  RCLCPP_DEBUG(this->get_logger(), "Elevation raw submap request: Position x=%f, y=%f, Length x=%f, y=%f.", requestedSubmapPosition.x(),
            requestedSubmapPosition.y(), requestedSubmapLength(0), requestedSubmapLength(1));
  boost::recursive_mutex::scoped_lock scopedLock(map_.getRawDataMutex());

  bool isSuccess{false};
  grid_map::GridMap subMap = map_.getRawGridMap().getSubmap(requestedSubmapPosition, requestedSubmapLength, isSuccess);
  scopedLock.unlock();

  if (request->layers.empty()) {
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap);
  } else {
    std::vector<std::string> layers;
    for (const std::string& layer : request->layers) {
      layers.push_back(layer);
    }
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap, layers);
  }
  return isSuccess;
}

bool ElevationMapping::disableUpdatesServiceCallback(std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  RCLCPP_INFO(this->get_logger(), "Disabling updates.");
  auto [parameters, parameterGuard]{parameters_.getDataToWrite()};
  parameters.updatesEnabled_ = false;
  return true;
}

bool ElevationMapping::enableUpdatesServiceCallback(std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  RCLCPP_INFO(this->get_logger(), "Enabling updates.");
  auto [parameters, parameterGuard]{parameters_.getDataToWrite()};
  parameters.updatesEnabled_ = true;
  return true;
}

bool ElevationMapping::initializeElevationMap() {
  const Parameters parameters{parameters_.getData()};
  if (parameters.initializeElevationMap_) {
    if (static_cast<elevation_mapping::InitializationMethods>(parameters.initializationMethod_) ==
        elevation_mapping::InitializationMethods::PlanarFloorInitializer) {

      // Listen to transform between mapFrameId_ and targetFrameInitSubmap_ and use z value for initialization
      try {
        if (!tfBuffer_.canTransform(parameters.mapFrameId_, parameters.targetFrameInitSubmap_, tf2::TimePointZero, tf2::durationFromSec(5.0))) {
          RCLCPP_WARN(this->get_logger(), "Could not initialize elevation map with constant height. (This warning can be ignored if TF tree is not available.)");
          return false;
        }
        geometry_msgs::msg::TransformStamped transform = tfBuffer_.lookupTransform( parameters.mapFrameId_, parameters.targetFrameInitSubmap_, tf2::TimePointZero);
        const auto& translation = transform.transform.translation;
        RCLCPP_DEBUG_STREAM(this->get_logger(), "Initializing with x: " << translation.x << " y: " << translation.y << " z: " << translation.z);

        const grid_map::Position positionRobot(translation.x, translation.y);

        // Move map before we apply the height values. This prevents unwanted behavior from intermediate move() calls in
        // updateMapLocation().
        map_.move(positionRobot);

        map_.setRawSubmapHeight(positionRobot, translation.z + parameters.initSubmapHeightOffset_,
                                parameters.initSubmapVariance_, parameters.lengthInXInitSubmap_, parameters.lengthInYInitSubmap_);
        return true;
      } catch (tf2::TransformException& ex) {
        RCLCPP_DEBUG(this->get_logger(), "%s", ex.what());
        RCLCPP_WARN(this->get_logger(), "Could not initialize elevation map with constant height. (This warning can be ignored if TF tree is not available.)");
        return false;
      }
    }
  }
  return true;
}

bool ElevationMapping::clearMapServiceCallback(std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  RCLCPP_INFO(this->get_logger(), "Clearing map...");
  bool success = map_.clear();
  success &= initializeElevationMap();
  RCLCPP_INFO(this->get_logger(), "Map cleared.");

  return success;
}

bool ElevationMapping::maskedReplaceServiceCallback(std::shared_ptr<grid_map_msgs::srv::SetGridMap::Request> request,
                                                    std::shared_ptr<grid_map_msgs::srv::SetGridMap::Response> /*response*/) {
  const Parameters parameters{parameters_.getData()};
  RCLCPP_INFO(this->get_logger(), "Masked replacing of map.");
  grid_map::GridMap sourceMap;
  grid_map::GridMapRosConverter::fromMessage(request->map, sourceMap);

  // Use the supplied mask or do not use a mask
  grid_map::Matrix mask;
  if (sourceMap.exists(parameters.maskedReplaceServiceMaskLayerName_)) {
    mask = sourceMap[parameters.maskedReplaceServiceMaskLayerName_];
  } else {
    mask = Eigen::MatrixXf::Ones(sourceMap.getSize()(0), sourceMap.getSize()(1));
  }

  boost::recursive_mutex::scoped_lock scopedLockRawData(map_.getRawDataMutex());

  // Loop over all layers that should be set
  for (auto sourceLayerIterator = sourceMap.getLayers().begin(); sourceLayerIterator != sourceMap.getLayers().end();
       sourceLayerIterator++) {
    // skip "mask" layer
    if (*sourceLayerIterator == parameters.maskedReplaceServiceMaskLayerName_) {
      continue;
    }
    grid_map::Matrix& sourceLayer = sourceMap[*sourceLayerIterator];
    // Check if the layer exists in the elevation map
    if (map_.getRawGridMap().exists(*sourceLayerIterator)) {
      grid_map::Matrix& destinationLayer = map_.getRawGridMap()[*sourceLayerIterator];
      for (grid_map::GridMapIterator destinationIterator(map_.getRawGridMap()); !destinationIterator.isPastEnd(); ++destinationIterator) {
        // Use the position to find corresponding indices in source and destination
        const grid_map::Index destinationIndex(*destinationIterator);
        grid_map::Position position;
        map_.getRawGridMap().getPosition(*destinationIterator, position);

        if (!sourceMap.isInside(position)) {
          continue;
        }

        grid_map::Index sourceIndex;
        sourceMap.getIndex(position, sourceIndex);
        // If the mask allows it, set the value from source to destination
        if (!std::isnan(mask(sourceIndex(0), sourceIndex(1)))) {
          destinationLayer(destinationIndex(0), destinationIndex(1)) = sourceLayer(sourceIndex(0), sourceIndex(1));
        }
      }
    } else {
      RCLCPP_ERROR(this->get_logger(), "Masked replace service: Layer %s does not exist!", sourceLayerIterator->c_str());
    }
  }

  return true;
}

bool ElevationMapping::saveMapServiceCallback(std::shared_ptr<grid_map_msgs::srv::ProcessFile::Request> request,
                                              std::shared_ptr<grid_map_msgs::srv::ProcessFile::Response> response) {
  RCLCPP_INFO(this->get_logger(), "Saving map to file.");
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseAll();
  std::string topic = std::string(this->get_namespace()) + "/elevation_map";
  if (!request->topic_name.empty()) {
    topic = std::string(this->get_namespace()) + "/" + std::string(request->topic_name);
  }
  response->success = static_cast<unsigned char>(grid_map::GridMapRosConverter::saveToBag(map_.getFusedGridMap(), request->file_path, topic));
  response->success = static_cast<unsigned char>(
      (grid_map::GridMapRosConverter::saveToBag(map_.getRawGridMap(), request->file_path + "_raw", topic + "_raw")) &&
      static_cast<bool>(response->success));
  return static_cast<bool>(response->success);
}

bool ElevationMapping::loadMapServiceCallback(std::shared_ptr<grid_map_msgs::srv::ProcessFile::Request> request,
                                              std::shared_ptr<grid_map_msgs::srv::ProcessFile::Response> response) {
  RCLCPP_WARN(this->get_logger(), "Loading from bag file.");
  boost::recursive_mutex::scoped_lock scopedLockFused(map_.getFusedDataMutex());
  boost::recursive_mutex::scoped_lock scopedLockRaw(map_.getRawDataMutex());

  std::string topic = std::string(this->get_namespace());
  if (!request->topic_name.empty()) {
    topic += "/" + std::string(request->topic_name);
  } else {
    topic += "/elevation_map";
  }

  response->success =
      static_cast<unsigned char>(grid_map::GridMapRosConverter::loadFromBag(request->file_path, topic, map_.getFusedGridMap()));
  response->success = static_cast<unsigned char>(
      grid_map::GridMapRosConverter::loadFromBag(request->file_path + "_raw", topic + "_raw", map_.getRawGridMap()) &&
      static_cast<bool>(response->success));

  // Update timestamp for visualization in ROS
  map_.setTimestamp(this->now());
  map_.postprocessAndPublishRawElevationMap();
  return static_cast<bool>(response->success);
}

bool ElevationMapping::reloadParametersServiceCallback(std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  (void)request;
  Parameters fallbackParameters{parameters_.getData()};

  const bool success{readParameters(true)};
  response->success = success;

  if (success) {
    response->message = "Successfully reloaded parameters!";
  } else {
    parameters_.setData(fallbackParameters);
    response->message = "Reloading parameters failed, reverted parameters to previous state!";
  }

  return true;
}

void ElevationMapping::resetMapUpdateTimer() {
  const Parameters parameters{parameters_.getData()};
  mapUpdateTimer_->cancel();
  rclcpp::Duration periodSinceLastUpdate = this->now() - map_.getTimeOfLastUpdate(this->get_clock()->get_clock_type());
  if (periodSinceLastUpdate > parameters.maxNoUpdateDuration_) {
    periodSinceLastUpdate = rclcpp::Duration::from_seconds(0.0);
  }
  mapUpdateTimer_ = this->create_wall_timer((parameters.maxNoUpdateDuration_ - periodSinceLastUpdate).to_chrono<std::chrono::nanoseconds>(), [this]() {
      this->mapUpdateTimerCallback();
      });
}

void ElevationMapping::stopMapUpdateTimer() {
  mapUpdateTimer_->cancel();
}

}  // namespace elevation_mapping
