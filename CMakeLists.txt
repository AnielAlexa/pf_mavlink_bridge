cmake_minimum_required(VERSION 3.10)
project(pf_mavlink_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(pf_mavlink_bridge_node
  src/pf_mavlink_bridge_node.cpp
  third_party/serial_port.cpp
  third_party/mavlink_manager.cpp
)

target_include_directories(pf_mavlink_bridge_node PRIVATE
  third_party
)

# MAVLink C v2 headers — vendored, treated as SYSTEM to suppress generated-code warnings
target_include_directories(pf_mavlink_bridge_node SYSTEM PRIVATE
  third_party/mavlink
)

ament_target_dependencies(pf_mavlink_bridge_node
  rclcpp sensor_msgs std_msgs nav_msgs geometry_msgs
)

target_link_libraries(pf_mavlink_bridge_node pthread)
target_compile_options(pf_mavlink_bridge_node PRIVATE -Wall -Wextra -O2)

install(TARGETS pf_mavlink_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config OPTIONAL)

ament_package()
