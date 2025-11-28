cmake_minimum_required(VERSION 3.8)
project(controller_reader)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# Try pkg-config first, then fall back to find_library
set(LIBEVDEV_FOUND FALSE)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(LIBEVDEV QUIET libevdev)
  if(LIBEVDEV_FOUND)
    set(LIBEVDEV_INCLUDE_DIRS ${LIBEVDEV_INCLUDE_DIRS})
    set(LIBEVDEV_LIBRARIES ${LIBEVDEV_LIBRARIES})
  endif()
endif()

if(NOT LIBEVDEV_FOUND)
  find_library(LIBEVDEV_LIB libevdev)
  if(LIBEVDEV_LIB)
    set(LIBEVDEV_LIBRARIES ${LIBEVDEV_LIB})
    # common include locations
    find_path(LIBEVDEV_INCLUDE_DIRS libevdev/libevdev.h
      PATHS /usr/include /usr/include/libevdev-1 /usr/local/include /usr/local/include/libevdev-1)
    set(LIBEVDEV_FOUND TRUE)
  else()
    message(FATAL_ERROR "libevdev not found. Please install libevdev (e.g., sudo apt install libevdev-dev)")
  endif()
endif()

add_executable(controller_reader_node
  src/controller_reader_node.cpp
)

target_include_directories(controller_reader_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${LIBEVDEV_INCLUDE_DIRS}
)

target_link_libraries(controller_reader_node
  ${LIBEVDEV_LIBRARIES}
)

ament_target_dependencies(controller_reader_node rclcpp sensor_msgs)

install(TARGETS controller_reader_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
