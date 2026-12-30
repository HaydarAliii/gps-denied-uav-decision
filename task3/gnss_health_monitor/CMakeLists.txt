cmake_minimum_required(VERSION 3.8)
project(gnss_health_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mrs_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(monitor src/gnss_health_monitor.cpp)
target_compile_features(monitor PUBLIC cxx_std_17)
ament_target_dependencies(monitor rclcpp mrs_msgs std_msgs std_srvs)

install(TARGETS monitor DESTINATION lib/${PROJECT_NAME})

ament_package()
