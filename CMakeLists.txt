cmake_minimum_required(VERSION 3.8)
project(zlac8015d_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_library(zlac8015d_hardware SHARED
  src/zlac8015d_system.cpp
)
target_include_directories(zlac8015d_hardware PRIVATE include)
target_compile_features(zlac8015d_hardware PUBLIC cxx_std_17)
ament_target_dependencies(zlac8015d_hardware
  rclcpp
  hardware_interface
  pluginlib
)

pluginlib_export_plugin_description_file(hardware_interface zlac8015d_hardware.xml)

install(TARGETS zlac8015d_hardware DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

# The experiment includes an offline C++17 model test. It never connects
# to ROS, CAN, or the motor driver and needs no additional test dependency.
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_no_breakaway_ladrc tests/test_no_breakaway_ladrc.cpp)
  target_include_directories(test_no_breakaway_ladrc PRIVATE include)
  target_compile_features(test_no_breakaway_ladrc PRIVATE cxx_std_17)
  add_test(NAME test_no_breakaway_ladrc COMMAND test_no_breakaway_ladrc)

  add_executable(test_no_breakaway_pid tests/test_no_breakaway_pid.cpp)
  target_include_directories(test_no_breakaway_pid PRIVATE include)
  target_compile_features(test_no_breakaway_pid PRIVATE cxx_std_17)
  add_test(NAME test_no_breakaway_pid COMMAND test_no_breakaway_pid)

  add_executable(test_wheel_continuous tests/test_wheel_continuous.cpp)
  target_include_directories(test_wheel_continuous PRIVATE include)
  target_compile_features(test_wheel_continuous PRIVATE cxx_std_17)
  add_test(NAME test_wheel_continuous COMMAND test_wheel_continuous)
endif()

# Separate, simulated current loop. Never link the CAN plugin into this library.
find_package(controller_interface REQUIRED)
find_package(Threads REQUIRED)
add_library(path_dry_plugins SHARED src/path_dry_plugins.cpp)
target_include_directories(path_dry_plugins PRIVATE include)
target_compile_features(path_dry_plugins PUBLIC cxx_std_17)
ament_target_dependencies(path_dry_plugins rclcpp hardware_interface controller_interface pluginlib)
target_link_libraries(path_dry_plugins Threads::Threads)
pluginlib_export_plugin_description_file(hardware_interface path_dry_system.xml)
pluginlib_export_plugin_description_file(controller_interface path_dry_controller.xml)
install(TARGETS path_dry_plugins DESTINATION lib)
if(BUILD_TESTING)
  add_executable(test_path_dry tests/test_path_dry.cpp)
  target_include_directories(test_path_dry PRIVATE include)
  target_compile_features(test_path_dry PRIVATE cxx_std_17)
  add_test(NAME test_path_dry COMMAND test_path_dry)
endif()

ament_package()
