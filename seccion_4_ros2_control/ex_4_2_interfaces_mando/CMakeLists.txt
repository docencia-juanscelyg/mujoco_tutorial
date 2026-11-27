# =============================================================================
# Ejemplo 4.2 — interfaces de mando y cambio en caliente de controlador.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_4_2_interfaces_mando LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(cambiar_modo src/cambiar_modo.cpp)
target_link_libraries(cambiar_modo rclcpp::rclcpp ${controller_manager_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

install(TARGETS cambiar_modo RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY urdf mjcf config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_cambiar_modo.launch.py TARGET test_cambiar_modo TIMEOUT 120)
endif()

ament_package()
