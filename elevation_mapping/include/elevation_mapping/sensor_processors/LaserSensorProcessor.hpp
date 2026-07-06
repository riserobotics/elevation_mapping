/*
 * LaserSensorProcessor.hpp
 *
 *  Created on: Sep 15, 2014
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#pragma once

#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"
#include "elevation_mapping/sensor_processors/SensorProcessorBase.hpp"

namespace elevation_mapping {

/*!
 * Sensor processor for laser range sensors.
 */
class LaserSensorProcessor : public SensorProcessorBase {
 public:
  /*!
   * Constructor.
   * @param node the ROS node.
   * @param input_name the name of the input topic prefix.
   * @param generalParameters the general parameters.
   */
  LaserSensorProcessor(rclcpp::Node* node, std::string input_name, const SensorProcessorBase::GeneralParameters& generalParameters);
  LaserSensorProcessor(rclcpp::Node* node, const SensorProcessorBase::GeneralParameters& generalParameters);
  /*!
   * Destructor.
   */
  ~LaserSensorProcessor() override;

 private:
  std::string input_name_ = "";

  /*!
   * Reads and verifies the parameters.
   * @return true if successful.
   */
  bool readParameters() override;

  /*!
   * Computes the elevation map height variances for each point in a point cloud with the
   * sensor model and the robot pose covariance.
   * @param[in] pointCloud the point cloud for which the variances are computed.
   * @param[in] robotPoseCovariance the robot pose covariance matrix.
   * @param[out] variances the elevation map height variances.
   * @return true if successful.
   */
  bool computeVariances(PointCloudType::ConstPtr pointCloud, const Eigen::Matrix<double, 6, 6>& robotPoseCovariance,
                        Eigen::VectorXf& variances) override;
};

} /* namespace elevation_mapping */
