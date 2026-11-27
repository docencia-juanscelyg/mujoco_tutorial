# =============================================================================
# Ejemplo 1.1 (C++) — bucle de simulación y periodo del péndulo.
# Basado en la plantilla del ejemplo 0.4 (ver su README para cada bloque).
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_1_1_bucle_simulacion LANGUAGES CXX)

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
find_package(mujoco_vendor REQUIRED)        # → mujoco::mujoco
# Librería exportada por el ejemplo 0.4: ModelPtr, DataPtr, cargar_modelo...
find_package(ex_0_4_hola_mujoco REQUIRED)   # → ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib
# GLFW crea la ventana del visor. QUIET: si no está, se compila todo lo demás.
find_package(glfw3 QUIET)

# --- Librería: teoría del péndulo, simulación y medida del periodo ------------
add_library(${PROJECT_NAME}_lib src/pendulo.cpp)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_lib PUBLIC
  ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib mujoco::mujoco ament_index_cpp::ament_index_cpp)

# --- Ejecutables ---------------------------------------------------------------
add_executable(periodo_pendulo src/periodo_pendulo.cpp)
target_link_libraries(periodo_pendulo ${PROJECT_NAME}_lib)
install(TARGETS periodo_pendulo RUNTIME DESTINATION lib/${PROJECT_NAME})

if(glfw3_FOUND)
  add_executable(visor_pendulo src/visor_pendulo.cpp)
  # glfw: target que define glfw3Config.cmake (paquete libglfw3-dev).
  target_link_libraries(visor_pendulo ${PROJECT_NAME}_lib glfw)
  install(TARGETS visor_pendulo RUNTIME DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "GLFW no encontrado (sudo apt install libglfw3-dev): no se compila visor_pendulo")
endif()

install(TARGETS ${PROJECT_NAME}_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# El modelo está FUERA del paquete (../models), compartido con la parte Python.
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../models/pendulo.xml
  DESTINATION share/${PROJECT_NAME}/models)

# --- Tests ---------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_unit_pendulo test/test_unit_pendulo.cpp)
  target_link_libraries(test_unit_pendulo ${PROJECT_NAME}_lib)

  add_launch_test(test/test_periodo_pendulo.launch.py
    TARGET test_periodo_pendulo
    ENV PERIODO_PENDULO_BIN=$<TARGET_FILE:periodo_pendulo>
    TIMEOUT 60)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mujoco_vendor ament_index_cpp ex_0_4_hola_mujoco)
ament_package()
