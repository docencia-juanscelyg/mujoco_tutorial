# =============================================================================
# Ejemplo 4.1 — URDF → MJCF y mujoco_ros2_control. Sin código C++: solo
# instala descripción, MJCF, configuración, launch y scripts.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_4_1_urdf_a_mjcf NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf mjcf config launch DESTINATION share/${PROJECT_NAME})
# PROGRAMS: se instalan con permiso de ejecución en lib/<paquete> (ros2 run).
install(PROGRAMS scripts/enviar_trayectoria.py scripts/generar_mjcf.sh
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_mjcf_generado test/test_mjcf_generado.py)
  add_launch_test(test/test_trayectoria.launch.py TARGET test_trayectoria TIMEOUT 120)
endif()

ament_package()
