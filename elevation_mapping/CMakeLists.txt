cmake_minimum_required(VERSION 3.5.1)
project(elevation_mapping)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Surpress warnings from PCL library
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()

find_package(ament_cmake REQUIRED)

find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(kindr REQUIRED)
find_package(kindr_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

find_package(Boost REQUIRED COMPONENTS system)
find_package(Eigen3 REQUIRED)

include_directories(include)
include_directories(${Eigen_INCLUDE_DIRS})

get_filename_component(_curr_dir "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
get_filename_component(_elevation_mapping "${_curr_dir}" DIRECTORY)
get_filename_component(_vision_dep "${_elevation_mapping}" DIRECTORY)
get_filename_component(_src_dir "${_vision_dep}" DIRECTORY)
get_filename_component(_ws_dir "${_src_dir}" DIRECTORY)
set(_ws_install "${_ws_dir}/install")
if(EXISTS "${_ws_install}")
  list(APPEND CMAKE_PREFIX_PATH "${_ws_install}")
endif()

#catkin_package(
#  INCLUDE_DIRS
#    include
#    ${Eigen_INCLUDE_DIRS}
#  LIBRARIES
#    ${PROJECT_NAME}_library
#  CATKIN_DEPENDS
#    ${CATKIN_PACKAGE_DEPENDENCIES}
#  DEPENDS
#    Boost
#)

include_directories(
  include
  SYSTEM
    ${Boost_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

###########
# Library #
###########

# Our custom pcl type with precompiled template instantiations.
add_library(${PROJECT_NAME}_pcl_types
  src/PointXYZRGBConfidenceRatio.cpp
)
ament_target_dependencies(${PROJECT_NAME}_pcl_types
  pcl_ros
  grid_map_core
)

add_library(${PROJECT_NAME}_library
  src/ElevationMapping.cpp
  src/ElevationMap.cpp
  src/input_sources/Input.cpp
  src/input_sources/InputSourceManager.cpp
  src/postprocessing/PostprocessorPool.cpp
  src/postprocessing/PostprocessingWorker.cpp
  src/postprocessing/PostprocessingPipelineFunctor.cpp
  src/RobotMotionMapUpdater.cpp
  src/sensor_processors/SensorProcessorBase.cpp
  src/sensor_processors/StructuredLightSensorProcessor.cpp
  src/sensor_processors/StereoSensorProcessor.cpp
  src/sensor_processors/LaserSensorProcessor.cpp
  src/sensor_processors/PerfectSensorProcessor.cpp
)

target_include_directories(
    ${PROJECT_NAME}_library PUBLIC include
)
ament_target_dependencies(${PROJECT_NAME}_library
  grid_map_core
  grid_map_ros
  grid_map_msgs
  kindr
  kindr_ros
  message_filters
  pcl_ros
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
  tf2_eigen
)
target_link_libraries(${PROJECT_NAME}_library
  ${PROJECT_NAME}_pcl_types
  ${Boost_LIBRARIES}
  Eigen3::Eigen
)

install(
  TARGETS ${PROJECT_NAME}_library
  DESTINATION lib/${PROJECT_NAME}
)

##############
# Executable #
##############

add_executable(${PROJECT_NAME}
  src/elevation_mapping_node.cpp
)

ament_target_dependencies(${PROJECT_NAME}
  tf2_eigen
  grid_map_core
  grid_map_ros
  grid_map_msgs
  kindr
  kindr_ros
  message_filters
  pcl_ros
  sensor_msgs
  std_msgs
  tf2
  tf2_eigen
)
target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}_library
  ${Boost_LIBRARIES}
)

install(TARGETS
  ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}_library
)

#############
## Install ##
#############

install(
  TARGETS 
    ${PROJECT_NAME}
    ${PROJECT_NAME}_pcl_types
    ${PROJECT_NAME}_library
  DESTINATION
    lib/${PROJECT_NAME}
)



install(
  DIRECTORY 
    config
  DESTINATION 
    share/${PROJECT_NAME}
)

##########
## Test ##
##########

# TODO: Update tests for ROS 2
#if(FALSE)  # CATKIN_ENABLE_TESTING - disabled for now
#  find_package(catkin REQUIRED
#    COMPONENTS
#      ${CATKIN_PACKAGE_DEPENDENCIES}
#      grid_map_filters
#      roslaunch
#      rostest
#  )
#
#  # Cummulative distribution
#  catkin_add_gtest(test_${PROJECT_NAME}_cumulative_distribution
#    test/ElevationMapTest.cpp
#    test/test_elevation_mapping.cpp
#    test/WeightedEmpiricalCumulativeDistributionFunctionTest.cpp
#  )
#  add_dependencies(test_${PROJECT_NAME}_cumulative_distribution
#    ${PROJECT_NAME}_library
#  )
#  target_link_libraries(test_${PROJECT_NAME}_cumulative_distribution
#    ${PROJECT_NAME}_library
#  )
#  target_include_directories(test_${PROJECT_NAME}_cumulative_distribution
#    PRIVATE
#      include
#  )
#  target_include_directories(test_${PROJECT_NAME}_cumulative_distribution
#    SYSTEM PUBLIC
#      ${catkin_INCLUDE_DIRS}
#  )
#
#  # Input sources
#  add_rostest_gtest(test_${PROJECT_NAME}_input_sources
#    test/input_sources/input_sources.test
#    test/input_sources/test_input_sources.cpp
#    test/input_sources/InputSourcesTest.cpp
#  )
#  add_dependencies(test_${PROJECT_NAME}_input_sources
#    ${PROJECT_NAME}_library
#  )
#  target_link_libraries(test_${PROJECT_NAME}_input_sources
#    ${PROJECT_NAME}_library
#  )
#  target_include_directories(test_${PROJECT_NAME}_input_sources
#    PRIVATE
#      include
#  )
#  target_include_directories(test_${PROJECT_NAME}_input_sources SYSTEM PUBLIC
#    ${Boost_INCLUDE_DIRS}
#    ${catkin_INCLUDE_DIRS}
#    ${Eigen_INCLUDE_DIRS}
#  )
#
#  # Postprocessor
#  add_rostest_gtest(test_${PROJECT_NAME}_postprocessor
#    test/postprocessing/postprocessor.test
#    test/postprocessing/main.cpp
#    test/postprocessing/PostprocessorTest.cpp
#  )
#  add_dependencies(test_${PROJECT_NAME}_postprocessor
#    ${PROJECT_NAME}_library
#  )
#  target_include_directories(test_${PROJECT_NAME}_postprocessor PRIVATE
#    include
#  )
#  target_include_directories(test_${PROJECT_NAME}_postprocessor SYSTEM PUBLIC
#    ${catkin_INCLUDE_DIRS}
#  )
#  target_link_libraries(test_${PROJECT_NAME}_postprocessor
#    ${GTEST_LIBRARIES}
#    ${PROJECT_NAME}_library
#    ${catkin_LIBRARIES}
#  )
#
#  # Thread safe parameter wrapper test
#  catkin_add_gtest(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
#    test/ThreadSafeParameterWrapperTest.cpp
#  )
#  add_dependencies(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
#    ${PROJECT_NAME}_library
#  )
#  target_link_libraries(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
#    ${PROJECT_NAME}_library
#    ${catkin_LIBRARIES}
#    gtest_main
#  )
#  target_include_directories(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
#    PRIVATE
#    include
#  )
#  target_include_directories(test_${PROJECT_NAME}_thread_safe_parameter_wrapper
#    SYSTEM PUBLIC
#    ${catkin_INCLUDE_DIRS}
#  )
#
#  find_package(cmake_code_coverage QUIET)
#  if(cmake_code_coverage_FOUND)
#      add_gtest_coverage(TEST_BUILD_TARGETS
#        test_${PROJECT_NAME}_cumulative_distribution
#      )
#      add_rostest_coverage(TEST_BUILD_TARGETS
#        test_${PROJECT_NAME}_input_sources
#      )
#      add_rostest_coverage(TEST_BUILD_TARGETS
#        test_${PROJECT_NAME}_postprocessor
#      )
#      add_gtest_coverage(TEST_BUILD_TARGETS
#        test_${PROJECT_NAME}_thread_safe_parameter_wrapper
#      )
#  endif()
#endif()  # End of test section (disabled)

###########
## Clang ##
###########

#find_package(cmake_clang_tools QUIET)
#if(cmake_clang_tools_FOUND)
#  add_default_clang_tooling()
#endif(cmake_clang_tools_FOUND)

ament_package()