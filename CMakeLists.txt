cmake_minimum_required(VERSION 3.8)
project(lidar_camera_calibration_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation)
find_package(Ceres REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
)

add_executable(calibration_node 
  src/main.cpp 
  src/calibrator.cpp
)

# Use ament_target_dependencies for ROS packages
ament_target_dependencies(calibration_node
  rclcpp
  sensor_msgs
  cv_bridge
  pcl_conversions
)

# Link non-ament packages manually
target_link_libraries(calibration_node
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  ${CERES_LIBRARIES}
)

install(TARGETS
  calibration_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  rviz
  launch
  scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
