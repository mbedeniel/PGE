cmake_minimum_required(VERSION 3.16)
project(montrac_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(Threads REQUIRED)

# Kinds of GPIO of the Montrac (header only), shared with montrac_gz_hardware so that the real and
# the Gazebo systems accept exactly the same description.
add_library(montrac_devices INTERFACE)
target_include_directories(montrac_devices INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(montrac_devices INTERFACE hardware_interface::hardware_interface)

# Link with the PLC, without ROS: Modbus TCP client and polling thread. Used by the hardware
# system and by montrac_plc_probe.
add_library(montrac_plc_link SHARED src/modbus_tcp_client.cpp src/plc_link.cpp)
target_compile_features(montrac_plc_link PUBLIC cxx_std_17)
target_include_directories(montrac_plc_link PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(montrac_plc_link PRIVATE Threads::Threads)

# ros2_control hardware system of the real conveyor.
add_library(${PROJECT_NAME} SHARED src/montrac_plc_system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  montrac_devices
  montrac_plc_link
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)
pluginlib_export_plugin_description_file(hardware_interface montrac_hardware_plugins.xml)

# Command-line reads and writes of PLC registers (no ROS).
add_executable(montrac_plc_probe src/plc_probe.cpp)
target_link_libraries(montrac_plc_probe montrac_plc_link)

install(TARGETS montrac_devices montrac_plc_link ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS montrac_plc_probe DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plc_link test/test_plc_link.cpp TIMEOUT 120)
  target_include_directories(test_plc_link PRIVATE test)
  target_link_libraries(test_plc_link montrac_plc_link Threads::Threads)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
