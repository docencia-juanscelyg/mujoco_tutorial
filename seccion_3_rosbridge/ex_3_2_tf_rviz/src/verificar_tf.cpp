// =============================================================================
// Ejemplo 3.2 — ¿Dibuja RViz lo mismo que simula MuJoCo?
//
// En el árbol TF hay dos versiones del efector:
//   mundo → … → efector         robot_state_publisher: URDF + /joint_states
//   mundo → mujoco/efector      el simulador: posición del site calculada por MuJoCo
// Este nodo mueve el brazo (senoides en /comandos) y, durante `duracion` s,
// compara ambas transformaciones EN EL MISMO INSTANTE (mismo sello de tiempo).
// Termina con código 0 si el error máximo es menor que `tolerancia` (1 mm).
//
//   ros2 run ex_3_2_tf_rviz verificar_tf --ros-args -p use_sim_time:=true
// =============================================================================
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2/exceptions.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nodo = std::make_shared<rclcpp::Node>("verificar_tf");
  const double duracion = nodo->declare_parameter("duracion", 5.0);
  const double tolerancia = nodo->declare_parameter("tolerancia", 0.001);

  // El buffer guarda las transformaciones recibidas (10 s de historia) y el
  // listener lo llena suscribiéndose a /tf y /tf_static.
  tf2_ros::Buffer buffer(nodo->get_clock());
  // En Rolling, TransformListener recibe el nodo por referencia (no el shared_ptr).
  // Crea su propio hilo para recibir /tf, independiente de nuestro bucle.
  tf2_ros::TransformListener listener(buffer, *nodo);
  auto pub = nodo->create_publisher<std_msgs::msg::Float64MultiArray>("comandos", 10);
  // Executor explícito (rclcpp::spin_some(nodo) está obsoleto en Rolling).
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nodo);

  // Esperar al primer /clock: con use_sim_time, now() vale 0 hasta entonces.
  while (rclcpp::ok() && nodo->now().nanoseconds() == 0) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  const rclcpp::Time inicio = nodo->now();
  double peor = 0.0, suma = 0.0, t_peor = 0.0, sello_urdf = 0.0;
  int muestras = 0;
  rclcpp::WallRate ritmo(50);
  while (rclcpp::ok() && (nodo->now() - inicio).seconds() < duracion) {
    // Mando: senoides en las dos joints (tiempo simulado).
    const double t = (nodo->now() - inicio).seconds();
    std_msgs::msg::Float64MultiArray mando;
    mando.data = {0.8 * std::sin(1.5 * t), -1.0 + 0.6 * std::sin(2.3 * t)};
    pub->publish(mando);
    executor.spin_some();

    try {
      // Pose de MuJoCo más reciente y, con su MISMO sello, la de robot_state_publisher.
      const auto mujoco = buffer.lookupTransform("mundo", "mujoco/efector", tf2::TimePointZero);
      const auto urdf = buffer.lookupTransform("mundo", "efector", mujoco.header.stamp,
          rclcpp::Duration::from_seconds(0.1));
      const auto & a = mujoco.transform.translation;
      const auto & b = urdf.transform.translation;
      const double error = std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
          (a.z - b.z) * (a.z - b.z));
      if (error > peor) {
        peor = error;
        t_peor = rclcpp::Time(mujoco.header.stamp).seconds() - inicio.seconds();
        sello_urdf = rclcpp::Time(urdf.header.stamp).seconds() - rclcpp::Time(mujoco.header.stamp).seconds();
      }
      suma += error;
      ++muestras;
    } catch (const tf2::TransformException &) {
      // Al principio todavía no hay TF: se ignora y se reintenta.
    }
    ritmo.sleep();
  }
  const bool ok = muestras > 0 && peor < tolerancia;
  RCLCPP_INFO(nodo->get_logger(), "%s muestras=%d error medio=%.2e m máximo=%.2e m (tolerancia %.0e)",
    ok ? "OK" : "FALLO", muestras, muestras ? suma / muestras : 0.0, peor, tolerancia);
  RCLCPP_INFO(nodo->get_logger(), "peor caso en t=%.3f s (sello URDF − sello MuJoCo = %.4f s)",
    t_peor, sello_urdf);
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
