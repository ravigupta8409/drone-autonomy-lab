cmake_minimum_required(VERSION 3.8)
project(drone_offboard)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

# C++ nodes
add_executable(circle_offboard src/circle_offboard.cpp)
ament_target_dependencies(circle_offboard rclcpp px4_msgs)
install(TARGETS circle_offboard DESTINATION lib/${PROJECT_NAME})

# Python nodes (run them as: ros2 run drone_offboard vio_to_px4.py)
install(PROGRAMS scripts/vio_to_px4.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
