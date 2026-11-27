# =============================================================================
# Ejemplo 4.3 — controlador de impedancia como plugin de ros2_control.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_4_3_controlador_impedancia LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

# El plugin es una librería COMPARTIDA: el controller_manager la carga en
# ejecución (dlopen) a través de pluginlib.
add_library(${PROJECT_NAME} SHARED src/controlador_impedancia.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  controller_interface::controller_interface hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools ${std_msgs_TARGETS})

# Registra controlador_impedancia.xml en el índice de plugins de controller_interface.
pluginlib_export_plugin_description_file(controller_interface controlador_impedancia.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/verificar_rigidez.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_unit_ley test/test_unit_ley.cpp)
  target_include_directories(test_unit_ley PRIVATE include)
  add_launch_test(test/test_rigidez.launch.py TARGET test_rigidez TIMEOUT 120)
endif()

ament_package()
