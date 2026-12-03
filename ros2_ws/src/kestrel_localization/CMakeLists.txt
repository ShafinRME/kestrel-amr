cmake_minimum_required(VERSION 3.8)
project(kestrel_localization)

find_package(ament_cmake REQUIRED)

# Install whichever resource folders exist (added as the package is built out).
# EXISTS is checked at configure time, so re-configure whenever a folder is added or removed.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR})
foreach(folder config launch params worlds maps behavior_trees rviz)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${folder})
    install(DIRECTORY ${folder} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

install(PROGRAMS scripts/save_map.py scripts/imu_bias_estimator.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_xmllint)  # schema download is flaky; package.xml is validated by colcon and rosdep
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_imu_bias test/test_imu_bias.py)
endif()

ament_package()
