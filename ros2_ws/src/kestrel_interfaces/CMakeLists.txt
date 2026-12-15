cmake_minimum_required(VERSION 3.8)
project(kestrel_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotState.msg"
  "msg/MissionStep.msg"
  "msg/Mission.msg"
  "srv/SetMode.srv"
  "action/ExecuteMission.action"
  "action/Dock.action"
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)  # license is declared once in the repository LICENSE file
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_xmllint)  # schema download is flaky; package.xml is validated by colcon and rosdep
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_interfaces test/test_interfaces.py)
endif()

ament_package()
