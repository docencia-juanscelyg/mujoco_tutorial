# =============================================================================
# Ejemplo 6.1 — Proyecto final: Go2 trotando en MuJoCo, mandado por /cmd_vel.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_6_1_go2_trote LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(mujoco_vendor REQUIRED)          # → mujoco::mujoco
find_package(ex_0_4_hola_mujoco REQUIRED)     # ModelPtr, DataPtr, cargar_modelo
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(glfw3 QUIET)                     # visor opcional (libglfw3-dev)

# --- MJCF generado al compilar (Python del venv: mujoco + mujoco-menagerie) ---
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(MJCF ${CMAKE_CURRENT_BINARY_DIR}/mjcf/escena_go2.xml)
add_custom_command(
  OUTPUT ${MJCF}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generar_escena_go2.py ${MJCF}
  DEPENDS scripts/generar_escena_go2.py
  COMMENT "Generando el MJCF del Go2 con ${Python3_EXECUTABLE}")
add_custom_target(escena_go2 ALL DEPENDS ${MJCF})

# --- Librería sin ROS: cinemática, trote y controlador sobre MuJoCo ------------
add_library(go2_trote STATIC src/pata_ik.cpp src/trote.cpp src/controlador_go2.cpp src/visor.cpp)
target_include_directories(go2_trote PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(go2_trote PUBLIC mujoco::mujoco)
if(glfw3_FOUND)
  target_compile_definitions(go2_trote PRIVATE CON_GLFW)
  target_link_libraries(go2_trote PRIVATE glfw)
else()
  message(WARNING "GLFW no encontrado (sudo apt install libglfw3-dev): go2_sim sin visor")
endif()

# --- Nodos ------------------------------------------------------------------------
add_executable(go2_sim src/go2_sim.cpp)
target_link_libraries(go2_sim go2_trote ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib
  ament_index_cpp::ament_index_cpp rclcpp::rclcpp tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${rosgraph_msgs_TARGETS})

add_executable(paseo src/paseo.cpp)
target_link_libraries(paseo rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS})

install(TARGETS go2_sim paseo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES ${MJCF} DESTINATION share/${PROJECT_NAME}/mjcf)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_unit_pata_ik test/test_unit_pata_ik.cpp)
  target_link_libraries(test_unit_pata_ik go2_trote ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib)
  target_compile_definitions(test_unit_pata_ik PRIVATE MJCF_GO2="${MJCF}")
  ament_add_gtest(test_unit_trote test/test_unit_trote.cpp)
  target_link_libraries(test_unit_trote go2_trote)
  # Integración sin ROS: el controlador en MuJoCo, más rápido que el tiempo real.
  ament_add_gtest(test_caminar test/test_caminar.cpp TIMEOUT 120)
  target_link_libraries(test_caminar go2_trote ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib)
  target_compile_definitions(test_caminar PRIVATE MJCF_GO2="${MJCF}")
  add_launch_test(test/test_paseo.launch.py TARGET test_paseo TIMEOUT 120)
endif()

ament_package()
