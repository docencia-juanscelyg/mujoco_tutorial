# =============================================================================
# tutorial_versions-extras.cmake
#
# ament_package(CONFIG_EXTRAS ...) copia este fichero al paquete instalado y
# lo ejecuta automáticamente cuando otro paquete hace:
#     find_package(tutorial_versions REQUIRED)
#
# Variables que deja definidas para ese paquete:
#   TUTORIAL_VERSIONS_YAML     ruta al versions.yaml instalado
#   TUTORIAL_MUJOCO_C_VERSION  versión de la librería C de MuJoCo (p. ej. "3.12.0")
# =============================================================================

# tutorial_versions_DIR lo fija find_package: <prefijo>/share/tutorial_versions/cmake
set(TUTORIAL_VERSIONS_YAML "${tutorial_versions_DIR}/../versions.yaml")

# CMake no sabe leer YAML. Buscamos la línea con sangría '  c: "3.12.0"'
# (clave mujoco.c, la única clave 'c' del fichero) y extraemos el número.
file(STRINGS "${TUTORIAL_VERSIONS_YAML}" _tutorial_linea_c REGEX "^[ ]+c:[ ]*\"[0-9.]+\"")
string(REGEX REPLACE ".*\"([0-9.]+)\".*" "\\1" TUTORIAL_MUJOCO_C_VERSION "${_tutorial_linea_c}")

# Si el formato del YAML cambia, mejor fallar al configurar que compilar con basura.
if(NOT TUTORIAL_MUJOCO_C_VERSION MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
  message(FATAL_ERROR "tutorial_versions: no se pudo leer mujoco.c de ${TUTORIAL_VERSIONS_YAML}")
endif()
