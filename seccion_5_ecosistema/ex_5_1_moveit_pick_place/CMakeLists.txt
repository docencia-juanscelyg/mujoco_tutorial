# =============================================================================
# Ejemplo 5.1 — Pick & place con MoveIt 2 sobre el Panda simulado en MuJoCo.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_5_1_moveit_pick_place LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mujoco_ros2_control_msgs REQUIRED)

# --- MJCF generado al compilar ----------------------------------------------
# scripts/generar_escena_panda.py adapta el Panda de Menagerie con MjSpec. Necesita
# el paquete Python mujoco del venv: FindPython3 usa el venv activo (VIRTUAL_ENV),
# por eso hay que compilar con el venv activado.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(MJCF ${CMAKE_CURRENT_BINARY_DIR}/mjcf/escena_panda.xml)
add_custom_command(
  OUTPUT ${MJCF}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generar_escena_panda.py ${MJCF}
  DEPENDS scripts/generar_escena_panda.py
  COMMENT "Generando el MJCF del Panda con ${Python3_EXECUTABLE}")
add_custom_target(escena_panda ALL DEPENDS ${MJCF})

# --- Geometría de la tarea (sin ROS): librería para el nodo y los tests -------
add_library(plan_agarre STATIC src/plan_agarre.cpp)
target_include_directories(plan_agarre PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

# --- Nodo pick_place ------------------------------------------------------------
add_executable(pick_place src/pick_place.cpp)
target_link_libraries(pick_place plan_agarre rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_move_group_interface
  moveit_ros_planning_interface::moveit_planning_scene_interface
  ${moveit_msgs_TARGETS} ${geometry_msgs_TARGETS} ${shape_msgs_TARGETS} ${std_msgs_TARGETS}
  ${mujoco_ros2_control_msgs_TARGETS})

install(TARGETS pick_place DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(FILES ${MJCF} DESTINATION share/${PROJECT_NAME}/mjcf)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_unit_plan_agarre test/test_unit_plan_agarre.cpp)
  target_link_libraries(test_unit_plan_agarre plan_agarre)
  add_launch_test(test/test_pick_place.launch.py TARGET test_pick_place TIMEOUT 240)
endif()

ament_package()
