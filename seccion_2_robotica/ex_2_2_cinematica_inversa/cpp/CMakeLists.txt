# =============================================================================
# Ejemplo 2.2 (C++) — cinemática inversa DLS. Basado en la plantilla del 0.4.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_2_2_cinematica_inversa LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(mujoco_vendor REQUIRED)
find_package(ex_2_1_jacobianos REQUIRED)   # brazo RRR, jacobiano_mujoco...

add_library(${PROJECT_NAME}_lib src/dls.cpp)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_lib PUBLIC ex_2_1_jacobianos::ex_2_1_jacobianos_lib)

add_executable(seguir_circulo_dls src/seguir_circulo_dls.cpp)
target_link_libraries(seguir_circulo_dls ${PROJECT_NAME}_lib)

install(TARGETS seguir_circulo_dls RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_unit_dls test/test_unit_dls.cpp)
  target_link_libraries(test_unit_dls ${PROJECT_NAME}_lib)
  add_launch_test(test/test_seguir_circulo_dls.launch.py
    TARGET test_seguir_circulo_dls
    ENV SEGUIR_CIRCULO_DLS_BIN=$<TARGET_FILE:seguir_circulo_dls>
    TIMEOUT 60)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mujoco_vendor ex_2_1_jacobianos)
ament_package()
