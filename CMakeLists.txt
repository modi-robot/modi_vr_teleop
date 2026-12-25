cmake_minimum_required(VERSION 3.16)
project(modi_vr_teleop LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(jsoncpp CONFIG REQUIRED)
find_package(OpenSSL REQUIRED)

add_library(teleop_core STATIC
  src/communication/teleop_trace.cpp
  src/control/pose_mapper.cpp
  src/control/one_euro_pose_filter.cpp
  src/control/stream_timing.cpp
  src/control/servo_line_stream.cpp
  src/control/teleop_controller.cpp
  src/robot/robot_types.cpp
  src/robot/robot_factory.cpp)
target_include_directories(teleop_core PUBLIC src)
target_link_libraries(teleop_core PUBLIC Eigen3::Eigen Threads::Threads)

add_library(teleop_communication STATIC
  src/communication/lan_access.cpp
  src/communication/quest_protocol.cpp
  src/communication/websocket_server.cpp)
target_link_libraries(teleop_communication PUBLIC teleop_core Boost::system JsonCpp::JsonCpp OpenSSL::SSL OpenSSL::Crypto)

# Build switches only control which factories are linked. robot.driver selects
# one of the registered backends and never silently falls back to another one.
find_package(vr_teleop_msgs QUIET)
set(_sdk ON)
set(_ros OFF)
if("$ENV{MODI_VR_DRIVER}" STREQUAL "both")
  set(_ros ON)
elseif("$ENV{MODI_VR_DRIVER}" STREQUAL "ros2_control_interface" OR
       (vr_teleop_msgs_FOUND AND NOT "$ENV{MODI_VR_DRIVER}" STREQUAL "modi_sdk"))
  set(_ros ON)
  set(_sdk OFF)
endif()
option(BUILD_MODI_SDK_DRIVER "Link the MODI SDK backend" ${_sdk})
option(BUILD_ROS2_CONTROL_INTERFACE "Link the ROS control backend" ${_ros})
if(BUILD_MODI_SDK_DRIVER OR BUILD_ROS2_CONTROL_INTERFACE)
  add_library(teleop_node STATIC src/vr_teleop_node.cpp)
  ament_target_dependencies(teleop_node rclcpp geometry_msgs sensor_msgs diagnostic_msgs)
  target_link_libraries(teleop_node teleop_communication)
  add_executable(modi_vr_teleop_node src/main.cpp)
  ament_target_dependencies(modi_vr_teleop_node ament_index_cpp)
  target_link_libraries(modi_vr_teleop_node teleop_node)
  install(TARGETS modi_vr_teleop_node DESTINATION lib/${PROJECT_NAME})
  install(PROGRAMS scripts/run_modi_vr_teleop.sh scripts/record_vr.py DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY config src/web DESTINATION share/${PROJECT_NAME})
  # 演示视频与性能图只用于仓库首页，控制器运行不依赖这些文件。
  install(DIRECTORY docs DESTINATION share/${PROJECT_NAME}
    PATTERN "clips" EXCLUDE PATTERN "ros2-*.png" EXCLUDE PATTERN "modi.png" EXCLUDE)
endif()
if(BUILD_MODI_SDK_DRIVER)
  target_compile_definitions(modi_vr_teleop_node PRIVATE BUILD_MODI_SDK_DRIVER)
  add_library(robot_driver_modi_sdk STATIC src/robot/drivers/modi_sdk/modi_robot.cpp)
  target_link_libraries(robot_driver_modi_sdk teleop_core)
  target_link_libraries(modi_vr_teleop_node robot_driver_modi_sdk)
  include(cmake/ModiSdk.cmake)
endif()
if(BUILD_ROS2_CONTROL_INTERFACE)
  if(NOT vr_teleop_msgs_FOUND)
    message(FATAL_ERROR "vr_teleop_msgs is missing. Build the included interfaces first "
      "or use colcon build --base-paths src/modi_vr_teleop src/modi_vr_teleop/interfaces "
      "--packages-up-to modi_vr_teleop (see README).")
  endif()
  install(PROGRAMS scripts/demo_ros2.py DESTINATION lib/${PROJECT_NAME})
  find_package(yaml-cpp REQUIRED)
  add_library(ros2_robot_profile STATIC src/robot/drivers/ros2_control_interface/robot_profile.cpp)
  ament_target_dependencies(ros2_robot_profile ament_index_cpp)
  target_link_libraries(ros2_robot_profile teleop_core yaml-cpp)
  target_link_libraries(teleop_node ros2_robot_profile)
  find_package(rclcpp_action REQUIRED)
  find_package(control_msgs REQUIRED)
  find_package(controller_manager_msgs REQUIRED)
  target_sources(teleop_node PRIVATE src/robot/drivers/ros2_control_interface/ros2_control_robot.cpp)
  target_compile_definitions(teleop_node PRIVATE BUILD_ROS2_CONTROL_INTERFACE)
  ament_target_dependencies(teleop_node vr_teleop_msgs rclcpp_action control_msgs controller_manager_msgs)
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_teleop
    test/mock_robot.cpp
    test/test_robot_factory.cpp
    test/test_pose_mapper.cpp
    test/test_teleop_controller.cpp
    test/test_quest_protocol.cpp
    test/test_ros2_access.cpp)
  target_link_libraries(test_teleop teleop_communication)
  if(BUILD_ROS2_CONTROL_INTERFACE)
    ament_add_gtest(test_robot_profile test/test_robot_profile.cpp)
    target_link_libraries(test_robot_profile ros2_robot_profile teleop_communication)
  endif()
endif()
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
