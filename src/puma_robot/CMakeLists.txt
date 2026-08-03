cmake_minimum_required(VERSION 3.8)
project(puma_robot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf rviz web
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(
  PROGRAMS
  scripts/puma_controller.py
  scripts/ros2_web_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES scripts/puma_command.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  ament_add_pytest_test(
    test_puma_command
    test/test_puma_command.py
  )
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
