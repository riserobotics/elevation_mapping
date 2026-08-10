/*
 * SensorProcessorBase.cpp
 *
 *  Created on: Jun 6, 2014
 *      Author: Péter Fankhauser, Hannes Keller
 *   Institute: ETH Zurich, ANYbotics
 */

#include "elevation_mapping/sensor_processors/SensorProcessorBase.hpp"

// PCL
#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/pcl_base.h>

// TF
#include <tf2_eigen/tf2_eigen.hpp>

// STL
#include <cmath>
#include <limits>
#include <vector>

#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"

namespace elevation_mapping {

SensorProcessorBase::SensorProcessorBase(rclcpp::Node* node, std::string input_name, const GeneralParameters& generalConfig)
    : node_(node), input_name_(input_name + "/"), tfBuffer_(node->get_clock()), transformListener_(tfBuffer_), firstTfAvailable_(false) {
  if (input_name == "/") {
    input_name_ = ""; // workaround for deprecated point cloud topic (no input name prefix)
  }
  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);
  transformationSensorToMap_.setIdentity();
  generalParameters_ = generalConfig;

  if (!node_->has_parameter(input_name_ + "sensor_processor/ignore_points_above")) {
  node_->declare_parameter<double>(input_name_ + "sensor_processor/ignore_points_above", std::numeric_limits<double>::infinity());
  }
  if (!node_->has_parameter(input_name_ + "sensor_processor/ignore_points_below")) {
    node_->declare_parameter<double>(input_name_ + "sensor_processor/ignore_points_below", std::numeric_limits<double>::infinity());
  }
  if (!node_->has_parameter(input_name_ + "sensor_processor/apply_voxelgrid_filter")) {
    node_->declare_parameter<bool>(input_name_ + "sensor_processor/apply_voxelgrid_filter", false);
  }
  if (!node_->has_parameter(input_name_ + "sensor_processor/voxelgrid_filter_size")) {
    node_->declare_parameter<double>(input_name_ + "sensor_processor/voxelgrid_filter_size", 0.0);
  }

  RCLCPP_DEBUG(node_->get_logger(),
      "Sensor processor general parameters are:"
      "\n\t- robot_base_frame_id: %s"
      "\n\t- map_frame_id: %s",
      generalConfig.robotBaseFrameId_.c_str(), generalConfig.mapFrameId_.c_str());
}

SensorProcessorBase::~SensorProcessorBase() = default;

bool SensorProcessorBase::readParameters() {
  Parameters parameters;
  node_->get_parameter(input_name_ + "sensor_processor/ignore_points_above", parameters.ignorePointsUpperThreshold_);
  node_->get_parameter(input_name_ + "sensor_processor/ignore_points_below", parameters.ignorePointsLowerThreshold_);

  node_->get_parameter(input_name_ + "sensor_processor/apply_voxelgrid_filter", parameters.applyVoxelGridFilter_);
  node_->get_parameter(input_name_ + "sensor_processor/voxelgrid_filter_size", parameters.sensorParameters_["voxelgrid_filter_size"]);
  parameters_.setData(parameters);
  return true;
}

bool SensorProcessorBase::process(const PointCloudType::ConstPtr pointCloudInput, const Eigen::Matrix<double, 6, 6>& robotPoseCovariance,
                                  const PointCloudType::Ptr pointCloudMapFrame, Eigen::VectorXf& variances, std::string sensorFrame) {
  const Parameters parameters{parameters_.getData()};
  sensorFrameId_ = sensorFrame;
  RCLCPP_DEBUG(node_->get_logger(), "Sensor Processor processing for frame %s", sensorFrameId_.c_str());

  // Update transformation at timestamp of pointcloud
  rclcpp::Time timeStamp(1000 * pointCloudInput->header.stamp);
  if (!updateTransformations(timeStamp)) {
    return false;
  }

  // Transform into sensor frame.
  PointCloudType::Ptr pointCloudSensorFrame(new PointCloudType);
  transformPointCloud(pointCloudInput, pointCloudSensorFrame, sensorFrameId_);

  // Remove Nans (optional voxel grid filter)
  filterPointCloud(pointCloudSensorFrame);

  // Specific filtering per sensor type
  filterPointCloudSensorType(pointCloudSensorFrame);

  // Remove outside limits in map frame
  if (!transformPointCloud(pointCloudSensorFrame, pointCloudMapFrame, generalParameters_.mapFrameId_)) {
    return false;
  }
  std::vector<PointCloudType::Ptr> pointClouds({pointCloudMapFrame, pointCloudSensorFrame});
  removePointsOutsideLimits(pointCloudMapFrame, pointClouds);

  // Compute variances
  return computeVariances(pointCloudSensorFrame, robotPoseCovariance, variances);
}

bool SensorProcessorBase::updateTransformations(const rclcpp::Time& timeStamp) {
  const Parameters parameters{parameters_.getData()};
  try {
    const auto timeout = tf2::durationFromSec(1.0);

    if (!tfBuffer_.canTransform(
          generalParameters_.mapFrameId_,
          sensorFrameId_,
          timeStamp,
          timeout)) {
    /*if (!tfBuffer_.canTransform(
          generalParameters_.mapFrameId_,
          sensorFrameId_,
          tf2::TimePointZero)) { */ 
      return false;
    }

    geometry_msgs::msg::TransformStamped transformStamped;

    transformStamped = tfBuffer_.lookupTransform(
        generalParameters_.mapFrameId_,
        sensorFrameId_,
        timeStamp);

    transformationSensorToMap_ = tf2::transformToEigen(transformStamped);

    transformStamped = tfBuffer_.lookupTransform(
        generalParameters_.robotBaseFrameId_,
        sensorFrameId_,
        timeStamp);

    Eigen::Affine3d transform;
    transform = tf2::transformToEigen(transformStamped);
    rotationBaseToSensor_.setMatrix(transform.rotation().matrix());
    translationBaseToSensorInBaseFrame_.toImplementation() = transform.translation();

    transformStamped = tfBuffer_.lookupTransform(
        generalParameters_.mapFrameId_,
        generalParameters_.robotBaseFrameId_,
        timeStamp);

    transform = tf2::transformToEigen(transformStamped);
    rotationMapToBase_.setMatrix(transform.rotation().matrix());
    translationMapToBaseInMapFrame_.toImplementation() = transform.translation();

    if (!firstTfAvailable_) {
      firstTfAvailable_ = true;
    }

    return true;
  } catch (tf2::TransformException& ex) {
    if (!firstTfAvailable_) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Initial transform not known yet, skipping updateTransformations.");
      return false;
    }
    RCLCPP_ERROR(node_->get_logger(), "%s", ex.what());
    return false;
  }
}

bool SensorProcessorBase::transformPointCloud(PointCloudType::ConstPtr pointCloud, PointCloudType::Ptr pointCloudTransformed,
                                              const std::string& targetFrame) {
  rclcpp::Time timeStamp(1000 * pointCloud->header.stamp);
  const std::string inputFrameId(pointCloud->header.frame_id);

  geometry_msgs::msg::TransformStamped transformStamped;
  try {
    if (!tfBuffer_.canTransform(targetFrame, inputFrameId, timeStamp, rclcpp::Duration::from_seconds(1.0))) {
      RCLCPP_ERROR(node_->get_logger(), "Could not transform from %s to %s.", inputFrameId.c_str(), targetFrame.c_str());
      return false;
    }
    transformStamped = tfBuffer_.lookupTransform(targetFrame, inputFrameId, timeStamp);
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR(node_->get_logger(), "%s", ex.what());
    return false;
  }

  Eigen::Affine3d transform = tf2::transformToEigen(transformStamped);
  pcl::transformPointCloud(*pointCloud, *pointCloudTransformed, transform.cast<float>());
  pointCloudTransformed->header.frame_id = targetFrame;
  RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Point cloud transformed to frame %s for time stamp %f.",
      targetFrame.c_str(), pointCloudTransformed->header.stamp / 1000.0);
  return true;
}

void SensorProcessorBase::removePointsOutsideLimits(PointCloudType::ConstPtr reference, std::vector<PointCloudType::Ptr>& pointClouds) {
  const Parameters parameters{parameters_.getData()};
  if (!std::isfinite(parameters.ignorePointsLowerThreshold_) && !std::isfinite(parameters.ignorePointsUpperThreshold_)) {
    return;
  }
  RCLCPP_DEBUG(node_->get_logger(), "Limiting point cloud to the height interval of [%f, %f] relative to the robot base.", parameters.ignorePointsLowerThreshold_,
            parameters.ignorePointsUpperThreshold_);

  pcl::PassThrough<pcl::PointXYZRGBConfidenceRatio> passThroughFilter(true);
  passThroughFilter.setInputCloud(reference);
  passThroughFilter.setFilterFieldName("z");  // TODO(max): Should this be configurable?
  double relativeLowerThreshold = translationMapToBaseInMapFrame_.z() + parameters.ignorePointsLowerThreshold_;
  double relativeUpperThreshold = translationMapToBaseInMapFrame_.z() + parameters.ignorePointsUpperThreshold_;
  passThroughFilter.setFilterLimits(relativeLowerThreshold, relativeUpperThreshold);
  pcl::IndicesPtr insideIndeces(new std::vector<int>);
  passThroughFilter.filter(*insideIndeces);

  for (auto& pointCloud : pointClouds) {
    pcl::ExtractIndices<pcl::PointXYZRGBConfidenceRatio> extractIndicesFilter;
    extractIndicesFilter.setInputCloud(pointCloud);
    extractIndicesFilter.setIndices(insideIndeces);
    PointCloudType tempPointCloud;
    extractIndicesFilter.filter(tempPointCloud);
    pointCloud->swap(tempPointCloud);
  }

  RCLCPP_DEBUG(node_->get_logger(), "removePointsOutsideLimits() reduced point cloud to %i points.", (int)pointClouds[0]->size());
}

bool SensorProcessorBase::filterPointCloud(const PointCloudType::Ptr pointCloud) {
  const Parameters parameters{parameters_.getData()};
  PointCloudType tempPointCloud;

  // Remove nan points.
  std::vector<int> indices;
  if (!pointCloud->is_dense) {
    pcl::removeNaNFromPointCloud(*pointCloud, tempPointCloud, indices);
    tempPointCloud.is_dense = true;
    pointCloud->swap(tempPointCloud);
  }

  // Reduce points using VoxelGrid filter.
  if (parameters.applyVoxelGridFilter_) {
    pcl::VoxelGrid<pcl::PointXYZRGBConfidenceRatio> voxelGridFilter;
    voxelGridFilter.setInputCloud(pointCloud);
    double filter_size = parameters.sensorParameters_.at("voxelgrid_filter_size");
    voxelGridFilter.setLeafSize(filter_size, filter_size, filter_size);
    voxelGridFilter.filter(tempPointCloud);
    pointCloud->swap(tempPointCloud);
  }
  RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "cleanPointCloud() reduced point cloud to %i points.", static_cast<int>(pointCloud->size()));
  return true;
}

bool SensorProcessorBase::filterPointCloudSensorType(const PointCloudType::Ptr /*pointCloud*/) {
  return true;
}

} /* namespace elevation_mapping */
