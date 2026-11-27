# =============================================================================
# Ejemplo 3.2 — TF, robot_state_publisher y RViz con el simulador del 3.1.
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(ex_3_2_tf_rviz LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(verificar_tf src/verificar_tf.cpp)
target_link_libraries(verificar_tf rclcpp::rclcpp tf2_ros::tf2_ros tf2::tf2
  ${std_msgs_TARGETS} ${geometry_msgs_TARGETS})

install(TARGETS verificar_tf RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY urdf rviz launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_tf_sincronizado.launch.py TARGET test_tf_sincronizado TIMEOUT 120)
endif()

ament_package()
