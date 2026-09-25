/*
 *  InputSourceManager.hpp
 *
 *  Created on: Oct 02, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#pragma once

#include "elevation_mapping/input_sources/Input.hpp"

#include "rclcpp/rclcpp.hpp"

namespace elevation_mapping {
class ElevationMapping;  // Forward declare to avoid cyclic import dependency.

/**
 * @brief An input source manager reads a list of input sources from the configuration and connects them to the appropriate callback of
 * elevation mapping.
 */
class InputSourceManager {
 public:
  /**
   * @brief Constructor.
   * @param node Used to resolve the namespace and setup the subscribers.
   */
  explicit InputSourceManager(rclcpp::Node* node);

  /**
   * @brief Configure the input sources.
   * This will configure all managed input sources.
   * @return True if configuring was successful.
   */
  bool configure();

  /**
   * @brief Registers the corresponding callback in the elevationMap.
   * @param map The map we want to link the input sources to.
   * @param callback pair of callback type strings and their corresponding
   * callback. E.g: std::make_pair("pointcloud",
   * &ElevationMap::pointCloudCallback), std::make_pair("depthimage",
   * &ElevationMap::depthImageCallback)
   * @tparam MsgT The message types of the callbacks
   * @return True if registering was successful.
   */
  bool registerCallbacks(ElevationMapping& map, std::pair<const char*, void (ElevationMapping::*)(sensor_msgs::msg::PointCloud2::ConstSharedPtr, bool, const SensorProcessorBase::Ptr&)> callback);

  /** 
   * @return The number of successfully configured input sources.
   */
  int getNumberOfSources();

 protected:
  //! A list of input sources.
  std::vector<Input> sources_;
  int sensor_number_;

  //! Node to load.
  rclcpp::Node* node_;
};

// Template definitions

inline bool InputSourceManager::registerCallbacks(ElevationMapping& map, std::pair<const char*, void (ElevationMapping::*)(sensor_msgs::msg::PointCloud2::ConstSharedPtr, bool, const SensorProcessorBase::Ptr&)> callback) {
  if (sources_.empty()) {
    RCLCPP_WARN(node_->get_logger(), "Not registering any callbacks, no input sources given. Did you configure the InputSourceManager?");
    return true;
  }
  for (Input& source : sources_) {
    bool callbackRegistered = false;
    if (source.getType() == callback.first) {
      source.registerCallback(map, callback.second);
      callbackRegistered = true;
    }
    
    if (not callbackRegistered) {
      RCLCPP_WARN(node_->get_logger(), "The configuration contains input sources of an unknown type: %s", source.getType().c_str());
      RCLCPP_WARN(node_->get_logger(), "Available types are:");
      RCLCPP_WARN(node_->get_logger(), "- %s", callback.first);
      
      return false;
    }
  }
  return true;
}

}  // namespace elevation_mapping
