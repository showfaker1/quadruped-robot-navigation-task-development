cmake_minimum_required(VERSION 3.8)
project(lite3_obstacle_cloud LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(obstacle_cloud_cpp obstacle_cloud.cpp)
target_compile_features(obstacle_cloud_cpp PRIVATE cxx_std_17)
target_compile_options(obstacle_cloud_cpp PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(obstacle_cloud_cpp rclcpp rcl_interfaces sensor_msgs tf2 tf2_ros)
