# =============================================================================
# Ejemplo 1.3 — actuadores y sensores con ruido, y su filtrado.
# Basado en la plantilla del ejemplo 0.4 (ver su README para cada bloque).
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_1_3_actuadores_sensores LANGUAGES CXX)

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
find_package(ex_0_4_hola_mujoco REQUIRED)   # ModelPtr, DataPtr, cargar_modelo

# --- Librería: filtros (sin MuJoCo), sensores, control y simulación ------------
add_library(${PROJECT_NAME}_lib
  src/filtros.cpp
  src/sensores.cpp
  src/control.cpp
  src/simulacion.cpp)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_lib PUBLIC
  ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib mujoco::mujoco ament_index_cpp::ament_index_cpp)

add_executable(simular_sensores src/simular_sensores.cpp)
target_link_libraries(simular_sensores ${PROJECT_NAME}_lib)

install(TARGETS simular_sensores RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY models launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_unit_filtros test/test_unit_filtros.cpp)
  target_link_libraries(test_unit_filtros ${PROJECT_NAME}_lib)

  ament_add_gtest(test_unit_simulacion test/test_unit_simulacion.cpp)
  target_link_libraries(test_unit_simulacion ${PROJECT_NAME}_lib)

  add_launch_test(test/test_simular_sensores.launch.py
    TARGET test_simular_sensores
    ENV SIMULAR_SENSORES_BIN=$<TARGET_FILE:simular_sensores>
    TIMEOUT 60)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mujoco_vendor ament_index_cpp ex_0_4_hola_mujoco)
ament_package()
