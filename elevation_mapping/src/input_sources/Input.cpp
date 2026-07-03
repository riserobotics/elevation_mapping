/*
 *  Input.cpp
 *
 *  Created on: Oct 06, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#include <memory>

#include "elevation_mapping/input_sources/Input.hpp"

#include "elevation_mapping/sensor_processors/LaserSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/PerfectSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StereoSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StructuredLightSensorProcessor.hpp"

namespace elevation_mapping {

Input::Input(rclcpp::Node node) : node_(node) {}

bool Input::configure(std::string name,
                      const SensorProcessorBase::GeneralParameters& generalSensorProcessorParameters) {
  Parameters parameters;
  parameters.isEnabled_ = !node_->has_parameter(name + "/enabled") || node_->get_parameter(name + "/enabled").as_bool();

  // Check that configuration exist and has an appropriate type.
  using nameAndType = std::pair<std::string, rclcpp::ParameterType>;
  for (const std::string& param : std::vector<std::string>{{"/type", rclcpp::ParameterType::PARAMETER_STRING},
                                                            {"/topic", rclcpp::ParameterType::PARAMETER_STRING},
                                                            {"/queue_size", rclcpp::ParameterType::PARAMETER_INT},
                                                            {"/publish_on_update", rclcpp::ParameterType::PARAMETER_BOOL},
                                                            {"/sensor_processor", XmlRpc::XmlRpcValue::TypeStruct}}) {
    if (!node_->has_parameter(name + param.first)) {
      RCLCPP_ERROR(node_->get_logger,
          "Could not configure input source %s because no %s was given.",
          name.c_str(), (name + param.first).c_str());
      return false;
    }
    if (node_->get_parameter(name + param.first).get_type() != param.second) {
      RCLCPP_ERROR(node_->get_logger(),
          "Could not configure input source %s because param %s has the "
          "wrong type.",
          name.c_str(), (name + param.first).c_str());
      return false;
    }
  }

  parameters.name_ = name;
  node_->get_parameter(name + "/type", parameters.type_);
  node_->get_parameter(name + "/topic", parameters.topic_);
  const int& queueSize = node_->get_parameter(name + "/queue_size").as_int();
  if (queueSize >= 0) {
    parameters.queueSize_ = static_cast<unsigned int>(queueSize);
  } else {
    RCLCPP_ERROR(node_->get_logger(), "The specified queue_size is negative.");
    return false;
  }
  node_->get_parameter(name + "/publish_on_update", parameters.publishOnUpdate_);

  parameters_.setData(parameters);

  // SensorProcessor
  if (!configureSensorProcessor(name, generalSensorProcessorParameters)) {
    return false;
  }

  RCLCPP_DEBUG(node_->get_logger(), "Configured %s:%s @ %s (publishing_on_update: %s), using %s to process data.\n", parameters.type_.c_str(),
            parameters.name_.c_str(), node_.resolve_topic_or_service_name(parameters.topic_, false).c_str(), parameters.publishOnUpdate_ ? "true" : "false",
            static_cast<std::string>(configuration["sensor_processor"]["type"]).c_str());
  return true;
}

std::string Input::getSubscribedTopic() const {
  const Parameters parameters{parameters_.getData()};
  return node_.resolve_topic_or_service_name(parameters.topic_, false);
}

bool Input::configureSensorProcessor(std::string name,
                                     const SensorProcessorBase::GeneralParameters& generalSensorProcessorParameters) {
  if (!node_->has_parameter(name + "/sensor_processor/type")) {
    RCLCPP_ERROR(node_->get_logger(), "Could not configure sensor processor of input source %s because no type was given.", name.c_str());
    return false;
  }
  if (node_->get_parameter(name + "/sensor_processor/type").get_type != rclcpp::ParameterType::PARAMETER_STRING) {
    RCLCPP_ERROR(node_->get_logger(),
        "Could not configure sensor processor of input source %s because the member 'type' has the "
        "wrong type.",
        name.c_str());
    return false;
  }
  std::string sensorType = node_->get_parameter(name + "/sensor_processor/type").as_string();
  if (sensorType == "structured_light") {
    sensorProcessor_ = std::make_unique<StructuredLightSensorProcessor>(node_, name, generalSensorProcessorParameters);
  } else if (sensorType == "stereo") {
    sensorProcessor_ = std::make_unique<StereoSensorProcessor>(node_, name, generalSensorProcessorParameters);
  } else if (sensorType == "laser") {
    sensorProcessor_ = std::make_unique<LaserSensorProcessor>(node_, name, generalSensorProcessorParameters);
  } else if (sensorType == "perfect") {
    sensorProcessor_ = std::make_unique<PerfectSensorProcessor>(node_, name, generalSensorProcessorParameters);
  } else {
    RCLCPP_ERROR(node_->get_logger(), "The sensor type %s is not available.", sensorType.c_str());
    return false;
  }

  return sensorProcessor_->readParameters();
}

}  // namespace elevation_mapping
