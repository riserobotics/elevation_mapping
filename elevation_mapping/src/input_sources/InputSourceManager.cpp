/*
 *  InputSourceManager.cpp
 *
 *  Created on: Oct 02, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#include "elevation_mapping/input_sources/InputSourceManager.hpp"
#include "elevation_mapping/ElevationMapping.hpp"

namespace elevation_mapping {

InputSourceManager::InputSourceManager(rclcpp::Node* node) : node_(node) {
  //if (!node->has_parameter("input_sources")) {
  //  node->declare_parameter<std::vector<std::string>>("input_sources", std::vector<std::string>{});
  //}
  std::string sensor_name;
  for (int i=1; true ; i++) {
    const std::string prefix = "sensor" + std::to_string(i);
    node_->declare_parameter<std::string>(prefix + ".name", "");
    
    // Check if the i-th sensor exists
    node_->get_parameter(prefix + ".name", sensor_name);
    if (sensor_name == "") {
      this->sensor_number_ = i - 1;
      break;
    }
  }

  for (int i=1; i<=this->sensor_number_ ; i++) {
    const std::string prefix = "sensor" + std::to_string(i);
    node_->declare_parameter<std::string>(prefix + ".type", "");
    node_->declare_parameter<std::string>(prefix + ".topic", "");
    node_->declare_parameter<int>(prefix + ".queue_size", 1);
    node_->declare_parameter<bool>(prefix + ".publish_on_update", true);
    node_->declare_parameter<std::string>(prefix + ".sensor_processor.type", "");
  }
}

bool InputSourceManager::configure() {
  bool successfulConfiguration = true;
  std::set<std::string> subscribedTopics;
  SensorProcessorBase::GeneralParameters generalSensorProcessorConfig{node_->get_parameter("robot_base_frame_id").as_string(),
                                                                      node_->get_parameter("map_frame_id").as_string()};
  // Get all input names
  //std::vector<std::string> input_names{node_->get_parameter("input_sources").as_string_array()};
  std::vector<std::string> input_names{};
  for (int i=1; i<=this->sensor_number_ ; i++) {
    input_names.push_back("sensor" + std::to_string(i));
  }
  
  // Configure all input sources in the list.
  for (const std::string& input_name : input_names) {
    Input source{(node_)};

    const bool configured{source.configure(input_name, generalSensorProcessorConfig)};
    if (!configured) {
      successfulConfiguration = false;
      continue;
    }

    if (!source.isEnabled()) {
      continue;
    }

    const std::string subscribedTopic{source.getSubscribedTopic()};
    const bool topicIsUnique{subscribedTopics.insert(subscribedTopic).second};

    if (topicIsUnique) {
      sources_.push_back(std::move(source));
    } else {
      RCLCPP_WARN(node_->get_logger(),
          "The input sources specification tried to subscribe to %s "
          "multiple times. Only subscribing once.",
          subscribedTopic.c_str());
      successfulConfiguration = false;
    }
  }

  return successfulConfiguration;
}

int InputSourceManager::getNumberOfSources() {
  return static_cast<int>(sources_.size());
}

}  // namespace elevation_mapping