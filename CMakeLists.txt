cmake_minimum_required(VERSION 3.8)
project(lidar_camera_calibration)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation)
find_package(Ceres REQUIRED)

add_library(calibrator STATIC src/calibrator.cpp)
target_include_directories(calibrator PUBLIC include ${PCL_INCLUDE_DIRS})
target_link_libraries(calibrator PUBLIC ${OpenCV_LIBRARIES} ${PCL_LIBRARIES} Ceres::ceres)
ament_target_dependencies(calibrator PUBLIC rclcpp)

add_executable(calibration_node src/main.cpp)
target_link_libraries(calibration_node calibrator)

install(TARGETS calibration_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/snapshot_tool.py scripts/verify_calibration.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_calibrator test/test_calibrator.cpp)
  target_link_libraries(test_calibrator calibrator)
endif()

ament_package()
