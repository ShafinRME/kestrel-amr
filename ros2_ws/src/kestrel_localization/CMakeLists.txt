cmake_minimum_required(VERSION 3.8)
project(kestrel_localization)

find_package(ament_cmake REQUIRED)

# Install whichever resource folders exist (added as the package is built out).
foreach(folder config launch params worlds maps behavior_trees)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${folder})
    install(DIRECTORY ${folder} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_xmllint)  # schema download is flaky; package.xml is validated by colcon and rosdep
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
