cmake_minimum_required(VERSION 3.5.1)
project(elevation_mapping_demos)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## Find catkin macros and libraries
find_package(ament_cmake REQUIRED)
find_package(elevation_mapping REQUIRED)
find_package(grid_map_rviz_plugin REQUIRED)
find_package(rviz_common REQUIRED)

# Example publisher
find_package(rclcpp REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)  

add_executable(grid_map_pub src/grid_map_pub.cpp)
ament_target_dependencies(grid_map_pub
  rclcpp
  grid_map_core
  grid_map_ros
  grid_map_msgs
)
install(
  TARGETS grid_map_pub
  DESTINATION lib/${PROJECT_NAME}
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if you package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need

#catkin_package(
  #INCLUDE_DIRS include
  #LIBRARIES
#  CATKIN_DEPENDS
#    elevation_mapping
#    grid_map_rviz_plugin
#    rviz
  #DEPENDS
#)

#############
## Install ##
#############

install(DIRECTORY config doc launch rviz sample_data
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/tf_to_pose_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

##############
##   Test   ##
##############
#if(CATKIN_ENABLE_TESTING)
#  find_package(catkin REQUIRED
#    COMPONENTS
#    roslaunch
#    )
#  catkin_add_gtest(test_${PROJECT_NAME}
#    test/empty_test.cpp
#  )
#
#  target_include_directories(test_${PROJECT_NAME}
#    PRIVATE
#      include
#    SYSTEM PUBLIC
#      ${catkin_INCLUDE_DIRS}
#  )
#
#  target_link_libraries(test_${PROJECT_NAME}
#    ${catkin_LIBRARIES}
#    gtest_main
#  )
#  roslaunch_add_file_check(launch)

  ###################
  ## Code_coverage ##
  ###################
#  find_package(cmake_code_coverage QUIET)
#  if(cmake_code_coverage_FOUND)
#    add_gtest_coverage(
#      TEST_BUILD_TARGETS
#        test_${PROJECT_NAME}
#    )
#  endif()
#endif()

ament_package()