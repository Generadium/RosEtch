cmake_minimum_required(VERSION 3.16)
project(rosetch_rviz LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

# Allows the geometry/state suite to run with ROS message headers and GTest even
# when this workstation does not have Humble's Qt5 RViz or Nav2 installed.
option(ROSETCH_CORE_ONLY "Build only route processing and state tests" OFF)
option(ROSETCH_CONNECTION_TESTS "Include asynchronous SSH/configuration tests" OFF)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(rosetch_route STATIC src/route_processor.cpp src/route_model.cpp)
set_target_properties(rosetch_route PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rosetch_route PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(rosetch_route PUBLIC
  geometry_msgs::geometry_msgs__rosidl_generator_cpp nav_msgs::nav_msgs__rosidl_generator_cpp)

if(NOT ROSETCH_CORE_ONLY OR ROSETCH_CONNECTION_TESTS)
  set(ROSETCH_QT_MAJOR 5 CACHE STRING "Qt major version (Humble uses 5)")
  find_package(Qt${ROSETCH_QT_MAJOR} REQUIRED COMPONENTS Widgets)
  set(CMAKE_AUTOMOC ON)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIBSSH REQUIRED IMPORTED_TARGET libssh)
  add_library(rosetch_connection STATIC src/robot_connection.cpp include/rosetch_rviz/robot_connection.hpp
    src/ssh_worker.cpp include/rosetch_rviz/ssh_worker.hpp)
  set_target_properties(rosetch_connection PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(rosetch_connection PUBLIC include)
  target_link_libraries(rosetch_connection PUBLIC
  Qt${ROSETCH_QT_MAJOR}::Widgets
  PkgConfig::LIBSSH)
endif()
if(NOT ROSETCH_CORE_ONLY)
  set(ros_dependencies rviz_common rviz_rendering rviz_default_plugins pluginlib
    rclcpp rclcpp_action nav2_msgs nav_msgs geometry_msgs visualization_msgs
    action_msgs rcl_interfaces lifecycle_msgs std_srvs tf2 tf2_ros)
  foreach(dependency IN LISTS ros_dependencies)
    find_package(${dependency} REQUIRED)
  endforeach()
  add_library(rosetch_rviz_plugins SHARED
    src/drawing_tool.cpp src/control_panel.cpp src/navigation_client.cpp
    include/rosetch_rviz/drawing_tool.hpp include/rosetch_rviz/control_panel.hpp
    include/rosetch_rviz/navigation_client.hpp)
  target_link_libraries(rosetch_rviz_plugins rosetch_route rosetch_connection
    rviz_common::rviz_common rviz_rendering::rviz_rendering pluginlib::pluginlib
    rclcpp::rclcpp rclcpp_action::rclcpp_action tf2::tf2 tf2_ros::tf2_ros)
  foreach(messages nav2_msgs nav_msgs geometry_msgs visualization_msgs action_msgs rcl_interfaces lifecycle_msgs std_srvs)
    target_link_libraries(rosetch_rviz_plugins ${messages}::${messages}__rosidl_typesupport_cpp)
  endforeach()
  pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)
  install(TARGETS rosetch_rviz_plugins LIBRARY DESTINATION lib)
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME discovery_tests COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_discovery.py ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_connection.cpp)
  add_test(NAME shutdown_tests COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_navigation_shutdown.py ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_connection.cpp)
  set_tests_properties(shutdown_tests PROPERTIES TIMEOUT 30)
  ament_add_gtest(route_tests test/route_tests.cpp)
  target_link_libraries(route_tests rosetch_route)
  if(ROSETCH_CONNECTION_TESTS)
    ament_add_gtest(connection_tests test/connection_tests.cpp)
    target_link_libraries(connection_tests rosetch_connection)
  endif()
  if(NOT ROSETCH_CORE_ONLY)
    ament_add_gtest(runtime_tests test/runtime_tests.cpp TIMEOUT 60)
    target_link_libraries(runtime_tests rosetch_rviz_plugins)
    set_tests_properties(runtime_tests PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=215;ROS_LOCALHOST_ONLY=1")
  endif()
endif()
install(TARGETS rosetch_route ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_package()
