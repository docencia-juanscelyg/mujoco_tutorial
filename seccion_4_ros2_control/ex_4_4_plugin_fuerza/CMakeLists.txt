# =============================================================================
# Ejemplo 4.4 — plugin de mujoco_ros2_control_plugins: sensor F/T de muñeca.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_4_4_plugin_fuerza LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(mujoco_vendor REQUIRED)
find_package(mujoco_ros2_control_plugins REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED src/sensor_fuerza_muneca.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC
  mujoco_ros2_control_plugins::mujoco_ros2_control_plugins mujoco::mujoco
  pluginlib::pluginlib rclcpp::rclcpp ${geometry_msgs_TARGETS})

# Registra el XML en el índice de plugins de mujoco_ros2_control_plugins:
# así lo encuentra el pluginlib::ClassLoader del hardware.
pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins sensor_fuerza_muneca.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY mjcf config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/verificar_fuerza.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_fuerza.launch.py TARGET test_fuerza TIMEOUT 120)
endif()

ament_package()
