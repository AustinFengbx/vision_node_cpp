cmake_minimum_required(VERSION 3.16)
project(vision_node_cpp CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(robomini_interfaces REQUIRED)

add_executable(vision_node_cpp
  src/vision_node.cpp
  src/detector.cpp
  src/legacy/config.cpp
  src/legacy/pose.cpp
  src/legacy/rune.cpp
)

target_include_directories(vision_node_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/vision_node_cpp/legacy>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(vision_node_cpp PUBLIC
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  cv_bridge::cv_bridge
  ${OpenCV_LIBS}
  robomini_interfaces::robomini_interfaces
)

# 截图工具：抓一帧 ROS 图像存 PNG
add_executable(snap src/snap.cpp)
target_link_libraries(snap PUBLIC
  rclcpp::rclcpp sensor_msgs::sensor_msgs cv_bridge::cv_bridge ${OpenCV_LIBS})

# 离线自检：不需要 ROS / 相机，用合成图验证灯效判定与位姿
add_executable(vision_selftest
  src/legacy/selftest.cpp
  src/legacy/config.cpp
  src/legacy/pose.cpp
  src/legacy/rune.cpp
)
target_include_directories(vision_selftest PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/vision_node_cpp/legacy>
)
target_link_libraries(vision_selftest PUBLIC ${OpenCV_LIBS})

install(TARGETS vision_node_cpp vision_selftest snap DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
