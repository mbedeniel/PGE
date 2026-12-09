cmake_minimum_required(VERSION 3.16)
project(montrac_gz_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(montrac_hardware REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# yaml-cpp 0.8 (Ubuntu 24.04) names its target yaml-cpp::yaml-cpp, older versions yaml-cpp.
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

# Conveyor simulation without ROS and without Gazebo, and the reader of the rail file.
add_library(montrac_rail_simulation SHARED
  src/rail_simulation.cpp
  src/segment_points.cpp
  src/rail_config_loader.cpp
)
target_compile_features(montrac_rail_simulation PUBLIC cxx_std_17)
target_include_directories(montrac_rail_simulation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(montrac_rail_simulation PRIVATE ${YAML_CPP_TARGET})

# Gazebo hardware system, loaded by gz_ros2_control.
add_library(${PROJECT_NAME} SHARED src/montrac_gazebo_system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# Only the header of gz_ros2_control::GazeboSimSystemInterface is needed: use the include directory
# of the exported gz_ros2_control target without linking its libraries, which Gazebo loads itself
# (same as mfja_yaskawa_gz_hardware).
get_target_property(gz_ros2_control_include_dirs
  gz_ros2_control::gz_ros2_control-system INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(${PROJECT_NAME} PRIVATE ${gz_ros2_control_include_dirs})
target_link_libraries(${PROJECT_NAME} PUBLIC
  montrac_rail_simulation
  montrac_hardware::montrac_devices
  gz-sim::gz-sim
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)

# Makes the class visible to the gz_ros2_control plugin loader.
pluginlib_export_plugin_description_file(gz_ros2_control montrac_gz_hardware_plugins.xml)

install(TARGETS montrac_rail_simulation ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(montrac_description REQUIRED)
  ament_add_gtest(test_rail_simulation test/test_rail_simulation.cpp)
  target_link_libraries(test_rail_simulation montrac_rail_simulation)
  # The rail file of montrac_description, as installed.
  ament_add_gtest(test_right_rail test/test_right_rail.cpp)
  target_link_libraries(test_right_rail montrac_rail_simulation)
  target_compile_definitions(test_right_rail PRIVATE
    MONTRAC_RAIL_FILE="${montrac_description_DIR}/../config/montrac_right_rail.yaml")
endif()

ament_package()
