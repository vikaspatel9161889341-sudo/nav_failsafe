cmake_minimum_required(VERSION 3.8)
project(nav_failsafe)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =================================================================
# Dependencies
# =================================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# =================================================================
# Mission Commander Node
# Arm -> Takeoff -> Nav2 navigate_to_pose -> Battery Failsafe -> PX4 native RTL
# =================================================================
add_executable(mission_commander src/mission_commander.cpp)
target_compile_features(mission_commander PUBLIC cxx_std_17)
ament_target_dependencies(mission_commander
  rclcpp
  rclcpp_action
  nav2_msgs
  mavros_msgs
  sensor_msgs
  geometry_msgs
  std_srvs
)

install(TARGETS mission_commander
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
