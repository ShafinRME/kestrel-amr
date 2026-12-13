cmake_minimum_required(VERSION 3.8)
project(kestrel_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# The control law, ROS-free, so the gtests can link it without a node.
add_library(kestrel_pp_core STATIC src/pure_pursuit_core.cpp)
set_target_properties(kestrel_pp_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(kestrel_pp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# The Nav2 plugin, loaded by controller_server through pluginlib.
add_library(kestrel_pure_pursuit SHARED src/kestrel_pure_pursuit.cpp)
target_link_libraries(kestrel_pure_pursuit kestrel_pp_core)
ament_target_dependencies(kestrel_pure_pursuit
  geometry_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib rclcpp rclcpp_lifecycle
  std_msgs tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_core kestrel_controller_plugin.xml)

install(TARGETS kestrel_pp_core kestrel_pure_pursuit
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_xmllint)  # schema download is flaky; package.xml is validated by colcon and rosdep
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_pure_pursuit_core test/test_pure_pursuit_core.cpp)
  target_link_libraries(test_pure_pursuit_core kestrel_pp_core)
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(kestrel_pure_pursuit)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(geometry_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib
  rclcpp rclcpp_lifecycle std_msgs tf2 tf2_geometry_msgs tf2_ros)
ament_package()
