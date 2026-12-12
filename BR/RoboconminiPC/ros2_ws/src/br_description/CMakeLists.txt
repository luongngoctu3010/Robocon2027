cmake_minimum_required(VERSION 3.16)
project(br_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description_launch test/test_description_launch.py)
endif()

ament_package()
