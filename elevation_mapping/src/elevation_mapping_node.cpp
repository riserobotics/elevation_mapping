/*
 * elevation_map_node.cpp
 *
 *  Created on: Oct 3, 2013
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#include <rclcpp/rclcpp.hpp>
#include "elevation_mapping/ElevationMapping.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  // override is required, as input source param names depend on device names
  // and device names are not known at compile time
  //options.automatically_declare_parameters_from_overrides(true);

  std::shared_ptr<elevation_mapping::ElevationMapping> node = std::make_shared<elevation_mapping::ElevationMapping>(options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

	rclcpp::shutdown();
	return 0;
}
