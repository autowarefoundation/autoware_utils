cmake_minimum_required(VERSION 3.14)
project(autoware_utils_image_transport)

find_package(autoware_cmake REQUIRED)
autoware_package()

if(BUILD_TESTING)
  ament_auto_add_gtest(test_${PROJECT_NAME} test/test_image_transport.cpp)
endif()

ament_auto_package()
