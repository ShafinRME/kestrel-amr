cmake_minimum_required(VERSION 3.8)
project(kestrel_gazebo)

find_package(ament_cmake REQUIRED)

# Install whichever resource folders exist (added as the package is built out).
# EXISTS is checked at configure time, so re-configure whenever a folder is added or removed.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR})
foreach(folder config launch params worlds maps behavior_trees rviz models)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${folder})
    install(DIRECTORY ${folder} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

install(PROGRAMS scripts/generate_warehouse.py scripts/make_apriltag_textures.py
  tools/drive_check.py tools/zone_check.py tools/tag_check.py tools/dock_check.py
  tools/detection_check.py tools/mission_check.py tools/ekf_check.py
  tools/map_tour.py tools/amcl_check.py tools/nav_check.py tools/run_recorder.py tools/benchmark.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_xmllint)  # schema download is flaky; package.xml is validated by colcon and rosdep
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_generate_warehouse test/test_generate_warehouse.py)
  ament_add_pytest_test(test_nav_check test/test_nav_check.py)
  ament_add_pytest_test(test_zone_check test/test_zone_check.py)
  ament_add_pytest_test(test_tag_check test/test_tag_check.py)
  ament_add_pytest_test(test_dock_check test/test_dock_check.py)
  ament_add_pytest_test(test_detection_check test/test_detection_check.py)
  ament_add_pytest_test(test_mission_check test/test_mission_check.py)
  ament_add_pytest_test(test_run_recorder test/test_run_recorder.py)
  ament_add_pytest_test(test_benchmark test/test_benchmark.py)
endif()

ament_package()
