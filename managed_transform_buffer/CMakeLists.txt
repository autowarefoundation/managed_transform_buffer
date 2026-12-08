cmake_minimum_required(VERSION 3.14)
project(managed_transform_buffer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(BUILD_EXAMPLES "Build examples" OFF)

find_package(ament_cmake_auto REQUIRED)
find_package(autoware_cmake REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/managed_transform_buffer.cpp
  src/managed_transform_buffer_provider.cpp
)

if(DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
  find_package(autoware_agnocast_wrapper REQUIRED)
  ament_target_dependencies(${PROJECT_NAME} autoware_agnocast_wrapper)
  autoware_agnocast_wrapper_setup(${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_ros_isolated_gtest(${PROJECT_NAME}_test test/test_managed_transform_buffer.cpp)
  target_link_libraries(${PROJECT_NAME}_test
    ${PROJECT_NAME}
  )

  ament_add_ros_isolated_gtest(${PROJECT_NAME}_force_dynamic_test
    test/test_managed_transform_buffer_force_dynamic.cpp)
  target_link_libraries(${PROJECT_NAME}_force_dynamic_test
    ${PROJECT_NAME}
  )
endif()

if(BUILD_EXAMPLES)
  message(STATUS "Building examples")
  add_executable(example_managed_transform_buffer examples/example_managed_transform_buffer.cpp)
  target_link_libraries(example_managed_transform_buffer ${PROJECT_NAME})
  install(TARGETS example_managed_transform_buffer
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS)
