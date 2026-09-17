cmake_minimum_required(VERSION 3.8)
project(unity_bringup)

find_package(ament_cmake REQUIRED)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_unity_bringup_package test/test_unity_bringup_package.py
  )
  ament_add_pytest_test(
    test_storage_templates test/test_storage_templates.py
  )
  ament_add_pytest_test(
    test_unity_system_launch test/test_unity_system_launch.py
  )
  ament_add_pytest_test(test_full_launch test/test_full_launch.py)
endif()

ament_package()
