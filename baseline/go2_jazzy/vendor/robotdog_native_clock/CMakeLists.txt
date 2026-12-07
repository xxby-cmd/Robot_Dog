cmake_minimum_required(VERSION 3.19)
project(robotdog_native_clock LANGUAGES CXX)
find_package(ament_cmake REQUIRED)

# This package never replaces the distribution's controller_manager package.
# Unsupported versions still build the rest of the application using that package.
set(clock_supported false)
set(clock_reason "unverified_controller_manager_version")
execute_process(COMMAND dpkg-query -W "-f=\${Version}" ros-jazzy-controller-manager
  OUTPUT_VARIABLE clock_debian_version RESULT_VARIABLE clock_version_result
  OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy"
    AND clock_version_result EQUAL 0 AND clock_debian_version MATCHES "^4[.]48[.]1(-|$)")
  set(clock_supported true)
  set(clock_reason "matched_version_and_public_headers")
endif()
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/provenance.json" clock_provenance)
set(clock_headers controller_manager.hpp controller_spec.hpp sleeping_policies.hpp)
foreach(header IN LISTS clock_headers)
  string(JSON expected_hash GET "${clock_provenance}" public_headers "${header}")
  file(READ "${CMAKE_CURRENT_SOURCE_DIR}/upstream/include/controller_manager/${header}" source_header)
  string(REPLACE "\r\n" "\n" source_header "${source_header}")
  string(SHA256 source_hash "${source_header}")
  set(installed_header "/opt/ros/jazzy/include/controller_manager/controller_manager/${header}")
  if(EXISTS "${installed_header}")
    file(SHA256 "${installed_header}" installed_hash)
  else()
    set(installed_hash "missing")
  endif()
  if(NOT installed_hash STREQUAL expected_hash OR NOT source_hash STREQUAL expected_hash)
    set(clock_supported false)
    set(clock_reason "unverified_controller_manager_headers")
  endif()
endforeach()

if(clock_supported)
  find_package(ros2_control_cmake REQUIRED)
  set_compiler_options()
  set(dependencies controller_interface controller_manager_msgs diagnostic_updater fmt
    generate_parameter_library hardware_interface libstatistics_collector lifecycle_msgs
    pluginlib rclcpp realtime_tools std_msgs)
  foreach(dependency IN LISTS dependencies)
    find_package(${dependency} REQUIRED)
  endforeach()
  generate_parameter_library(controller_manager_parameters upstream/src/controller_manager_parameters.yaml)
  # Preserve the upstream include spelling without exporting a second
  # controller_manager development package into the workspace.
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/compat/controller_manager")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/compat/controller_manager/controller_manager_parameters.hpp"
    "#include <robotdog_native_clock/controller_manager_parameters.hpp>\n")
  add_library(controller_manager SHARED upstream/src/controller_manager.cpp)
  target_compile_features(controller_manager PUBLIC cxx_std_17)
  target_include_directories(controller_manager PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/compat>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/upstream/include>")
  target_link_libraries(controller_manager PUBLIC controller_manager_parameters
    controller_interface::controller_interface diagnostic_updater::diagnostic_updater
    hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle realtime_tools::realtime_tools
    libstatistics_collector::libstatistics_collector fmt::fmt
    ${std_msgs_TARGETS} ${controller_manager_msgs_TARGETS})
  install(TARGETS controller_manager LIBRARY DESTINATION lib)
else()
  message(WARNING "RobotDog native clock backport not enabled: ${clock_reason}; distribution library retained")
endif()
configure_file(clock-support.json.in clock-support.json @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/clock-support.json" provenance.json LICENSE UPSTREAM.md
  DESTINATION share/${PROJECT_NAME})
ament_package()
