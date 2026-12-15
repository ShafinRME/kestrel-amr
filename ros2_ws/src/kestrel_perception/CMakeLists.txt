cmake_minimum_required(VERSION 3.8)
project(kestrel_perception)

find_package(ament_cmake REQUIRED)

# Install whichever resource folders exist (added as the package is built out).
# EXISTS is checked at configure time, so re-configure whenever a folder is added or removed.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR})
foreach(folder config launch params worlds maps behavior_trees rviz)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${folder})
    install(DIRECTORY ${folder} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

install(PROGRAMS scripts/tag_localizer.py scripts/dock_server.py scripts/object_detector.py
  scripts/camera_geometry.py DESTINATION lib/${PROJECT_NAME})

# Trained detector (ml/ is AGPL-3.0, see ml/README.md)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/ml/models)
  install(DIRECTORY ml/models DESTINATION share/${PROJECT_NAME}/ml)
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_xmllint)  # schema download is flaky; package.xml is validated by colcon and rosdep
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tag_localizer test/test_tag_localizer.py)
  ament_add_pytest_test(test_dock_server test/test_dock_server.py)
  ament_add_pytest_test(test_object_detector test/test_object_detector.py)
  ament_add_pytest_test(test_capture_dataset test/test_capture_dataset.py)
endif()

ament_package()
