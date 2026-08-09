#include <chrono>
#include <memory>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class GridMapPublisher : public rclcpp::Node
{
public:
  GridMapPublisher()
  : Node("grid_map_publisher"),
    map_({"elevation"})
  {
    publisher_ =
      create_publisher<grid_map_msgs::msg::GridMap>(
        "/grid_map",
        rclcpp::QoS(1).reliable().transient_local());

    // 5 m x 5 m, with 1 m per cell => 5 x 5 cells.
    map_.setFrameId("map");
    map_.setGeometry(
      grid_map::Length(5.0, 5.0),
      1.0,
      grid_map::Position(0.0, 0.0));

    // Initialize all 25 cells.
    map_["elevation"].setConstant(std::numeric_limits<float>::quiet_NaN());

    // Example values.
    map_.at("elevation", grid_map::Index(0, 0)) = 1.0;
    map_.at("elevation", grid_map::Index(0, 1)) = 1.0;
    map_.at("elevation", grid_map::Index(0, 2)) = 1.0;
    map_.at("elevation", grid_map::Index(0, 3)) = 1.0;
    map_.at("elevation", grid_map::Index(1, 0)) = 1.0;
    map_.at("elevation", grid_map::Index(1, 1)) = 1.0;
    map_.at("elevation", grid_map::Index(2, 2)) = 2.0;
    map_.at("elevation", grid_map::Index(4, 4)) = 3.0;

    timer_ = create_wall_timer(
      1s,
      std::bind(&GridMapPublisher::publishMap, this));
  }

private:
  void publishMap()
  {
    map_.setTimestamp(now().nanoseconds());

    auto message =
      grid_map::GridMapRosConverter::toMessage(map_);

    publisher_->publish(*message);

    RCLCPP_INFO(
      get_logger(),
      "Published 5x5 grid map");
  }

  grid_map::GridMap map_;

  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GridMapPublisher>());
  rclcpp::shutdown();
  return 0;
}