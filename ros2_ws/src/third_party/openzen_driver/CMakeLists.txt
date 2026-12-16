cmake_minimum_required(VERSION 3.10)
project(openzen_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Build the archived OpenZen source locally so the robot does not depend on
# GitHub/Bitbucket availability during installation.
set(ZEN_USE_STATIC_LIBS ON CACHE BOOL "Build OpenZen as a static library" FORCE)
set(ZEN_STATIC_LINK_LIBCXX OFF CACHE BOOL "Do not statically link libstdc++" FORCE)
set(ZEN_BLUETOOTH OFF CACHE BOOL "Disable Bluetooth support" FORCE)
set(ZEN_BLUETOOTH_BLE OFF CACHE BOOL "Disable BLE support" FORCE)
set(ZEN_PCAN OFF CACHE BOOL "Disable PCAN support" FORCE)
set(ZEN_NETWORK OFF CACHE BOOL "Disable network streaming" FORCE)
set(ZEN_CSHARP OFF CACHE BOOL "Disable C# bindings" FORCE)
set(ZEN_PYTHON OFF CACHE BOOL "Disable Python bindings" FORCE)
set(ZEN_TESTS OFF CACHE BOOL "Disable OpenZen unit tests" FORCE)
set(ZEN_EXAMPLES OFF CACHE BOOL "Disable OpenZen examples" FORCE)
set(ZEN_USE_BINARY_LIBRARIES OFF CACHE BOOL "Use vendored source dependencies" FORCE)

add_subdirectory(openzen)

add_executable(openzen_node src/openzen_node.cpp)
target_compile_options(openzen_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(openzen_node OpenZen)
ament_target_dependencies(openzen_node rclcpp sensor_msgs std_msgs std_srvs)

install(TARGETS openzen_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
