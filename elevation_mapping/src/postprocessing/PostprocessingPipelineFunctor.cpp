/*
 * PostprocessingPipelineFunctor.cpp
 *
 *  Created on: Sep. 14, 2020
 *      Author: Magnus Gärtner
 *   Institute: ETH Zurich, ANYbotics
 *
 *  Note. Large parts are adopted from grid_map_demos/FiltersDemo.cpp.
 */
#include <sstream> // For debugging only
#include <grid_map_ros/grid_map_ros.hpp>

#include "elevation_mapping/postprocessing/PostprocessingPipelineFunctor.hpp"

namespace elevation_mapping {

PostprocessingPipelineFunctor::PostprocessingPipelineFunctor(rclcpp::Node* node)
    : node_(node), filterChain_("grid_map::GridMap"), filterChainConfigured_(false) {
  // TODO (magnus) Add logic when setting up failed. What happens actually if it is not configured?
  declareParameters();
  readParameters();
  const Parameters parameters{parameters_.getData()};
  publisher_ = node_->create_publisher<grid_map_msgs::msg::GridMap>(parameters.outputTopic_, rclcpp::QoS(1).transient_local());
  if (publishPointCloud_) {
    pc2_publisher_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("elevation_pointcloud", rclcpp::QoS(1).transient_local());
  }


  // Setup filter chain.
  if (!node_->has_parameter(parameters.filterChainParametersName_) ||
      !filterChain_.configure(parameters.filterChainParametersName_, node_->get_node_logging_interface(), node_->get_node_parameters_interface())) {
    RCLCPP_WARN(node_->get_logger(), "Could not configure the filter chain. Will publish the raw elevation map without postprocessing!");
    return;
  }

  filterChainConfigured_ = true;
}

PostprocessingPipelineFunctor::~PostprocessingPipelineFunctor() = default;

void PostprocessingPipelineFunctor::declareParameters() {
  if (!node_->has_parameter("elevation_map_raw")) {
    node_->declare_parameter("output_topic", std::string("elevation_map_raw"));
  }
  if (!node_->has_parameter("postprocessor_pipeline_name")) {
    node_->declare_parameter("postprocessor_pipeline_name", std::string("postprocessor_pipeline"));
  }
  if (!node_->has_parameter("publish_point_cloud")) {
    node_->declare_parameter("publish_point_cloud", false);
  }
}

void PostprocessingPipelineFunctor::readParameters() {
  Parameters parameters;
  node_->get_parameter("output_topic", parameters.outputTopic_);
  node_->get_parameter("postprocessor_pipeline_name", parameters.filterChainParametersName_);
  node_->get_parameter("publish_point_cloud", publishPointCloud_);
  parameters_.setData(parameters);
}

grid_map::GridMap PostprocessingPipelineFunctor::operator()(GridMap& inputMap) {
  if (not filterChainConfigured_) {
    RCLCPP_WARN_ONCE(node_->get_logger(), "No postprocessing pipeline was configured. Forwarding the raw elevation map!");
    return inputMap;
  }

  grid_map::GridMap outputMap;
  if (not filterChain_.update(inputMap, outputMap)) {
    RCLCPP_ERROR(node_->get_logger(), "Could not perform the grid map filter chain! Forwarding the raw elevation map!");
    return inputMap;
  }

  return outputMap;
}

void PostprocessingPipelineFunctor::publish(const GridMap& gridMap) const {
  // Publish filtered output grid map.
  std::unique_ptr<grid_map_msgs::msg::GridMap> outputMessage = grid_map::GridMapRosConverter::toMessage(gridMap);
  publisher_->publish(*outputMessage);
  if (publishPointCloud_) {
    std::unique_ptr<sensor_msgs::msg::PointCloud2> pcMessage = std::make_unique<sensor_msgs::msg::PointCloud2>();
    std::string target_layer = "elevation";
    grid_map::GridMapRosConverter::toPointCloud(gridMap, target_layer, *pcMessage);
    pc2_publisher_->publish(*pcMessage);
    RCLCPP_DEBUG(node_->get_logger(), "Elevation map raw has been published as pointcloud message.");
  }

  RCLCPP_DEBUG(node_->get_logger(), "Elevation map raw has been published.");
}

bool PostprocessingPipelineFunctor::hasSubscribers() const {
  if (publishPointCloud_) {
    return publisher_->get_subscription_count() > 0 || pc2_publisher_->get_subscription_count() > 0;
  }
  return publisher_->get_subscription_count() > 0;
}

}  // namespace elevation_mapping
