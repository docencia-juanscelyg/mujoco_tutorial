# =============================================================================
# Ejemplo 3.1 — nodo simulador propio. Basado en la plantilla del ejemplo 0.4.
# La simulación (sin ROS) va en una librería que también usa el ejemplo 3.2.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_3_1_nodo_simulador LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(mujoco_vendor REQUIRED)
find_package(ex_0_4_hola_mujoco REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# --- Librería de simulación (sin ROS) ------------------------------------------
add_library(${PROJECT_NAME}_lib src/simulador.cpp)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_lib PUBLIC
  ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib mujoco::mujoco ament_index_cpp::ament_index_cpp)

# --- Nodo ROS 2 ------------------------------------------------------------------
add_executable(nodo_simulador src/nodo_simulador.cpp)
target_link_libraries(nodo_simulador ${PROJECT_NAME}_lib rclcpp::rclcpp
  ${rosgraph_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS} tf2_ros::tf2_ros)

install(TARGETS nodo_simulador RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY models launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_unit_simulador test/test_unit_simulador.cpp)
  target_link_libraries(test_unit_simulador ${PROJECT_NAME}_lib)
  add_launch_test(test/test_nodo_simulador.launch.py TARGET test_nodo_simulador TIMEOUT 90)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mujoco_vendor ament_index_cpp ex_0_4_hola_mujoco)
ament_package()
