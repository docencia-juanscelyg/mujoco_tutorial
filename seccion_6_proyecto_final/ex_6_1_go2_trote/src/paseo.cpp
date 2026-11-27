// Ejemplo 6.1 — Nodo que manda un paseo por /cmd_vel y lo evalúa con /odom.
//
// Fases (mando constante en cada una, publicado a 50 Hz):
//   1. "recto"     vx = 0.4 m/s durante 6 s
//   2. "curva"     vx = 0.2 m/s, ωz = 0.6 rad/s durante 6 s
//   3. "parado"    mando nulo durante 2 s
// Con la odometría (tiempo simulado) informa de la distancia, la velocidad media y
// el giro de cada fase, y de la altura mínima del cuerpo. Sale con 0 si:
//   - en "recto" avanza > 1.5 m y se desvía < 0.3 m de lado;
//   - en "curva" gira > 2.5 rad (de 3.6 pedidos);
//   - en "parado" se queda quieto (|v| < 0.05 m/s al final);
//   - el cuerpo no baja nunca de 0.2 m (no se cae).
//
// Uso (con go2_sim en marcha):
//   ros2 run ex_6_1_go2_trote paseo
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

namespace
{

struct Fase
{
  std::string nombre;
  double duracion, vx, wz;
};

struct Muestra
{
  double t, x, y, z, yaw, vx;
};

double yaw_de(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nodo = rclcpp::Node::make_shared("paseo");
  const std::vector<Fase> fases = {
    {"recto", 6.0, 0.4, 0.0}, {"curva", 6.0, 0.2, 0.6}, {"parado", 2.0, 0.0, 0.0}};

  std::mutex mutex;
  std::vector<Muestra> odom;
  auto sub = nodo->create_subscription<nav_msgs::msg::Odometry>(
    "odom", 50, [&](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex);
      odom.push_back({rclcpp::Time(m->header.stamp).seconds(), m->pose.pose.position.x,
          m->pose.pose.position.y, m->pose.pose.position.z, yaw_de(m->pose.pose.orientation),
          m->twist.twist.linear.x});
    });
  auto pub = nodo->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  rclcpp::executors::SingleThreadedExecutor ejecutor;
  ejecutor.add_node(nodo);
  std::thread hilo([&]() {ejecutor.spin();});

  // Espera a que llegue odometría y el robot se asiente.
  while (rclcpp::ok()) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!odom.empty() && odom.back().t > 1.0) {break;}
    }
    std::this_thread::sleep_for(50ms);
  }

  // --- Mandos -------------------------------------------------------------------
  std::vector<std::size_t> inicio_fase;
  for (const auto & f : fases) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      inicio_fase.push_back(odom.size());
    }
    RCLCPP_INFO(nodo->get_logger(), "Fase '%s': vx = %.1f m/s, wz = %.1f rad/s, %.0f s",
      f.nombre.c_str(), f.vx, f.wz, f.duracion);
    const auto fin = std::chrono::steady_clock::now() + std::chrono::duration<double>(f.duracion);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < fin) {
      geometry_msgs::msg::Twist t;
      t.linear.x = f.vx;
      t.angular.z = f.wz;
      pub->publish(t);
      std::this_thread::sleep_for(20ms);
    }
  }
  pub->publish(geometry_msgs::msg::Twist());

  // --- Evaluación con la odometría ----------------------------------------------
  std::vector<Muestra> o;
  {
    std::lock_guard<std::mutex> lock(mutex);
    o = odom;
  }
  inicio_fase.push_back(o.size());
  bool ok = true;
  double z_min = 1e9;
  for (std::size_t i = inicio_fase.front(); i < o.size(); ++i) {z_min = std::min(z_min, o[i].z);}
  for (std::size_t k = 0; k < fases.size(); ++k) {
    const auto & a = o[inicio_fase[k]];
    const auto & b = o[inicio_fase[k + 1] - 1];
    // Desplazamiento en el marco del robot al empezar la fase.
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double adelante = std::cos(a.yaw) * dx + std::sin(a.yaw) * dy;
    const double lado = -std::sin(a.yaw) * dx + std::cos(a.yaw) * dy;
    double giro = 0.0;                     // suma de incrementos (sin saltos de ±π)
    for (std::size_t i = inicio_fase[k] + 1; i < inicio_fase[k + 1]; ++i) {
      giro += std::remainder(o[i].yaw - o[i - 1].yaw, 2.0 * M_PI);
    }
    const double dur = b.t - a.t;
    RCLCPP_INFO(nodo->get_logger(),
      "%-7s %.1f s: adelante %.2f m, lado %+.2f m, v media %.2f m/s, giro %+.2f rad",
      fases[k].nombre.c_str(), dur, adelante, lado, std::hypot(dx, dy) / dur, giro);
    if (fases[k].nombre == "recto") {ok &= adelante > 1.5 && std::abs(lado) < 0.3;}
    if (fases[k].nombre == "curva") {ok &= giro > 2.5;}
    if (fases[k].nombre == "parado") {ok &= std::abs(b.vx) < 0.05;}
  }
  ok &= z_min > 0.2;
  RCLCPP_INFO(nodo->get_logger(), "Altura mínima del cuerpo %.3f m. Resultado: %s", z_min,
    ok ? "OK" : "FALLO");

  ejecutor.cancel();
  hilo.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
