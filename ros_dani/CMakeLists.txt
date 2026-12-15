cmake_minimum_required(VERSION 3.5)
project(ros_dani)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# Wheel odometry (was odometry_publisher / DaNI_odom.cpp in ROS 1)
add_executable(odometry_publisher src/dani_odom.cpp)
target_link_libraries(odometry_publisher Eigen3::Eigen)
ament_target_dependencies(odometry_publisher rclcpp geometry_msgs nav_msgs tf2_ros)
install(TARGETS odometry_publisher DESTINATION lib/${PROJECT_NAME})

# Python nodes: ros2 run ros_dani dani_serial.py / bag_recorder.py / record.py
install(PROGRAMS scripts/dani_serial.py scripts/bag_recorder.py scripts/record.py scripts/find_ports.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config udev DESTINATION share/${PROJECT_NAME})

ament_package()
