cmake_minimum_required(VERSION 3.8)
project(ssl20N3_drive)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

set(LDROBOT_SDK_INSTALL_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/sdk_ldrobotsensorteam_ssl20n3_v1.3.9_linux_stable_linux_20260120-16-18"
  CACHE PATH "LDROBOT SSL-20N3 SDK install directory (contains include/ and lib/)"
)

set(SDK_INSTALL_DIR "${LDROBOT_SDK_INSTALL_DIR}")
set(SDK_DRIVER_SO "${SDK_INSTALL_DIR}/lib/ldlidar_driver/libldlidar_driver_ssl_shared.so")

include_directories(
  ${PROJECT_SOURCE_DIR}/include
  ${SDK_INSTALL_DIR}/include/ldlidar_driver
  ${ament_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_lib SHARED
  src/lidar_serial.cpp
  src/line_drive_node.cpp
  src/cmd_interface_linux.cpp
  src/rtrnet.cpp
)
set_target_properties(${PROJECT_NAME}_lib PROPERTIES
  BUILD_RPATH "\$ORIGIN"
  INSTALL_RPATH "\$ORIGIN"
)

target_link_libraries(${PROJECT_NAME}_lib
  ${SDK_DRIVER_SO}
  pthread
  ${rclcpp_LIBRARIES}
  ${std_msgs_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
)

ament_target_dependencies(${PROJECT_NAME}_lib rclcpp std_msgs sensor_msgs)

add_executable(ssl20N3_drive_node
  src/main.cpp
)
set_target_properties(ssl20N3_drive_node PROPERTIES
  BUILD_RPATH "\$ORIGIN;\$ORIGIN/.."
  INSTALL_RPATH "\$ORIGIN;\$ORIGIN/.."
)

target_link_libraries(ssl20N3_drive_node
  ${PROJECT_NAME}_lib
  ${SDK_DRIVER_SO}
  ${rclcpp_LIBRARIES}
  ${std_msgs_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
)

install(TARGETS
  ssl20N3_drive_node
  ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  ${SDK_DRIVER_SO}
  DESTINATION lib
)

ament_package()


