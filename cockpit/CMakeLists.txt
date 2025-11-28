cmake_minimum_required(VERSION 3.8)
project(cockpit)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(front_cam_node src/front_cam_node.cpp)
ament_target_dependencies(front_cam_node rclcpp sensor_msgs cv_bridge)
target_include_directories(front_cam_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(front_cam_node ${OpenCV_LIBRARIES})

install(TARGETS front_cam_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()


