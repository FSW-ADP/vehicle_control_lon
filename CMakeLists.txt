cmake_minimum_required(VERSION 3.5)
project(vehicle_control_long)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options() #(-Wall -Wextra) #-Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(car_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(vehicle_control_long
	src/vehicleControlLong.cpp
	src/speed_controller.cpp
	)
ament_target_dependencies(vehicle_control_long rclcpp ackermann_msgs car_msgs sensor_msgs tf2 tf2_msgs rclcpp_action)
TARGET_LINK_LIBRARIES(vehicle_control_long dl -lboost_system)# -pthread  -lcrypt -lm -lpthread)


install(TARGETS
  vehicle_control_long
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
