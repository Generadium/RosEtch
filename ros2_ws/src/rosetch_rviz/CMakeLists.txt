cmake_minimum_required(VERSION 3.16)
project(rosetch_rviz VERSION 0.2.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SSH REQUIRED IMPORTED_TARGET libssh)
set(ros_packages geometry_msgs nav_msgs visualization_msgs nav2_msgs action_msgs
  rcl_interfaces lifecycle_msgs std_srvs rclcpp rclcpp_action tf2 tf2_ros
  pluginlib rviz_common rviz_rendering rviz_default_plugins)
foreach(dependency IN LISTS ros_packages)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(rosetch_core STATIC src/route_processor.cpp src/route_model.cpp src/navigation_state.cpp)
set_target_properties(rosetch_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rosetch_core PUBLIC include)
target_link_libraries(rosetch_core PUBLIC
  geometry_msgs::geometry_msgs__rosidl_generator_cpp nav_msgs::nav_msgs__rosidl_generator_cpp)

add_library(rosetch_remote STATIC src/ssh_worker.cpp src/robot_connection.cpp
  include/rosetch_rviz/ssh_worker.hpp include/rosetch_rviz/robot_connection.hpp)
set_target_properties(rosetch_remote PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rosetch_remote PUBLIC include)
target_link_libraries(rosetch_remote PUBLIC Qt5::Widgets PkgConfig::SSH)

add_library(rosetch_rviz_plugins SHARED src/navigation_client.cpp src/control_panel.cpp src/drawing_tool.cpp
  include/rosetch_rviz/navigation_client.hpp include/rosetch_rviz/control_panel.hpp
  include/rosetch_rviz/drawing_tool.hpp)
target_link_libraries(rosetch_rviz_plugins rosetch_core rosetch_remote
  rviz_common::rviz_common rviz_rendering::rviz_rendering pluginlib::pluginlib
  rclcpp::rclcpp rclcpp_action::rclcpp_action tf2::tf2 tf2_ros::tf2_ros)
foreach(messages geometry_msgs nav_msgs visualization_msgs nav2_msgs action_msgs
    rcl_interfaces lifecycle_msgs std_srvs)
  target_link_libraries(rosetch_rviz_plugins ${messages}::${messages}__rosidl_typesupport_cpp)
endforeach()
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)
install(TARGETS rosetch_rviz_plugins LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_gtest(core_tests test/core_tests.cpp)
  target_link_libraries(core_tests rosetch_core)
  ament_add_gtest(remote_tests test/remote_tests.cpp)
  target_link_libraries(remote_tests rosetch_remote)
  ament_add_gtest(integration_tests test/integration_tests.cpp TIMEOUT 180)
  target_link_libraries(integration_tests rosetch_rviz_plugins)
  set_tests_properties(integration_tests PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=214;ROS_LOCALHOST_ONLY=1;QT_QPA_PLATFORM=offscreen")
  add_test(NAME remote_programs COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/remote_programs.py ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_connection.cpp)
  set_tests_properties(remote_programs PROPERTIES TIMEOUT 35)
endif()
ament_package()
