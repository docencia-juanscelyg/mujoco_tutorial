# =============================================================================
# Ejemplo 0.4 — "Hola MuJoCo" en C++
#
# Es también la PLANTILLA de los paquetes C++ del tutorial: copia este fichero
# como punto de partida. Cada bloque está explicado en el README del ejemplo.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_0_4_hola_mujoco LANGUAGES CXX)

# --- Opciones de compilación -------------------------------------------------
# C++17 salvo que colcon pase otro estándar.
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
# Sin tipo de compilación, CMake no optimiza: usamos RelWithDebInfo por defecto.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

# --- Dependencias ------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)      # localizar share/<paquete>/models
# MuJoCo SIEMPRE desde mujoco_vendor: define el target importado mujoco::mujoco.
# NUNCA find_package(mujoco): podría encontrar el libmujoco-dev de Ubuntu,
# que es otra versión.
find_package(mujoco_vendor REQUIRED)
# Versiones congeladas del tutorial → variable TUTORIAL_MUJOCO_C_VERSION.
find_package(tutorial_versions REQUIRED)

# --- Librería con el código reutilizable --------------------------------------
# El ejecutable y los tests enlazan esta librería: así se prueba el mismo código
# que se ejecuta.
add_library(${PROJECT_NAME}_lib src/simulacion.cpp)
# Código independiente de la posición (-fPIC): imprescindible para que otros
# paquetes puedan meter esta librería estática dentro de una librería
# compartida (lo hacen los ejemplos de la sección 3).
set_target_properties(${PROJECT_NAME}_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>      # al compilar
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)               # para otros paquetes
# PUBLIC: quien enlace la librería hereda MuJoCo y ament_index_cpp.
target_link_libraries(${PROJECT_NAME}_lib PUBLIC mujoco::mujoco ament_index_cpp::ament_index_cpp)
# La versión congelada se pasa al código como macro de texto.
target_compile_definitions(${PROJECT_NAME}_lib PUBLIC
  TUTORIAL_MUJOCO_C_VERSION="${TUTORIAL_MUJOCO_C_VERSION}")

# --- Ejecutable ----------------------------------------------------------------
add_executable(hola_mujoco src/hola_mujoco.cpp)
target_link_libraries(hola_mujoco ${PROJECT_NAME}_lib)

# --- Instalación ---------------------------------------------------------------
install(TARGETS ${PROJECT_NAME}_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
# lib/<paquete>/ es donde `ros2 run` busca los ejecutables.
install(TARGETS hola_mujoco RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
# Modelos MJCF y launch → share/<paquete>/ (los encuentra ament_index).
install(DIRECTORY models launch DESTINATION share/${PROJECT_NAME})

# --- Tests ---------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Tests unitarios de la librería (versiones, carga de modelos).
  ament_add_gtest(test_unit_simulacion test/test_unit_simulacion.cpp)
  target_link_libraries(test_unit_simulacion ${PROJECT_NAME}_lib)

  # Tests de física: 1000 pasos del péndulo.
  ament_add_gtest(test_unit_mil_pasos test/test_unit_mil_pasos.cpp)
  target_link_libraries(test_unit_mil_pasos ${PROJECT_NAME}_lib)

  # Test de integración: ejecuta el binario instalado y comprueba su salida.
  add_launch_test(test/test_hola_mujoco.launch.py
    TARGET test_hola_mujoco
    ENV HOLA_MUJOCO_BIN=$<TARGET_FILE:hola_mujoco>
    TIMEOUT 60)
endif()

# Exporta la librería para que otros paquetes puedan usarla con find_package.
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mujoco_vendor ament_index_cpp)
ament_package()
