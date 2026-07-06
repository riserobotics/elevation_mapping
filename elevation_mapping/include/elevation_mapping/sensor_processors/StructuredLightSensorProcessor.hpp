/*
 * StructuredLightSensorProcessor.hpp
 *
 *  Created on: Feb 5, 2014
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#pragma once

#include <elevation_mapping/sensor_processors/SensorProcessorBase.hpp>
#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"

namespace elevation_mapping {

/*!
 * Sensor processor for StructuredLight-type (PrimeSense) structured light sensors.
 */
class StructuredLightSensorProcessor : public SensorProcessorBase {
 public:
  /*!
   * Constructor.
   * @param node the ROS node.
   * @param input_name the name of the input topic prefix.
   * @param generalParameters the general parameters.
   */
  StructuredLightSensorProcessor(rclcpp::Node* node, std::string input_name, const SensorProcessorBase::GeneralParameters& generalParameters);
  StructuredLightSensorProcessor(rclcpp::Node* node, const SensorProcessorBase::GeneralParameters& generalParameters);

  /*!
   * Destructor.
   */
  ~StructuredLightSensorProcessor() override;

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

  /*!
   * Cuts off points that are not within the cutoff interval
   * @param pointCloud the point cloud to filter.
   * @return true if successful.
   */
  bool filterPointCloudSensorType(PointCloudType::Ptr pointCloud) override;
};
} /* namespace elevation_mapping */
