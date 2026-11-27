# =============================================================================
# tutorial_versions: hace accesible versions.yaml a los paquetes colcon.
#
# - Instala versions.yaml en share/tutorial_versions/.
# - Python:  from tutorial_versions import cargar
# - CMake:   find_package(tutorial_versions) → TUTORIAL_MUJOCO_C_VERSION
# No compila nada (LANGUAGES NONE): solo instala ficheros.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(tutorial_versions NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Única fuente de verdad: el versions.yaml de la raíz del repositorio.
# Se instala una COPIA; tras editar el YAML hay que recompilar este paquete.
set(TUTORIAL_VERSIONS_YAML "${CMAKE_CURRENT_SOURCE_DIR}/../../versions.yaml")
if(NOT EXISTS "${TUTORIAL_VERSIONS_YAML}")
  message(FATAL_ERROR "No se encuentra ${TUTORIAL_VERSIONS_YAML}")
endif()
install(FILES "${TUTORIAL_VERSIONS_YAML}" DESTINATION share/${PROJECT_NAME})

# Instala la carpeta tutorial_versions/ como módulo Python.
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_cargar test/test_cargar.py)
endif()

# CONFIG_EXTRAS: los paquetes que hagan find_package(tutorial_versions)
# ejecutarán este .cmake y recibirán TUTORIAL_MUJOCO_C_VERSION.
ament_package(CONFIG_EXTRAS cmake/tutorial_versions-extras.cmake)
