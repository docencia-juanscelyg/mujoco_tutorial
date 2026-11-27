// =============================================================================
// Ejemplo 4.2 — Cambio en caliente entre mando de posición y de esfuerzo.
//
// Mismas joints, mismo actuador (motor), dos controladores con interfaces distintas:
//   1. POSICIÓN: manda q = (0.6, −0.8) por /control_posicion/commands.
//   2. Cambia a ESFUERZO con el servicio /controller_manager/switch_controller
//      y manda par cero: el brazo queda "suelto" y cae por la gravedad.
//   3. Vuelve a POSICIÓN y recupera el objetivo.
// Imprime el error, la caída y lo que tarda cada cambio. Código 0 si todo cumple.
//
//   ros2 run ex_4_2_interfaces_mando cambiar_modo
// =============================================================================
#include <rclcpp/rclcpp.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>

using namespace std::chrono_literals;
using SwitchController = controller_manager_msgs::srv::SwitchController;

class CambiarModo : public rclcpp::Node
{
public:
  CambiarModo()
  : Node("cambiar_modo")
  {
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](const sensor_msgs::msg::JointState & m) {
        for (size_t i = 0; i < m.name.size(); ++i) {q_[m.name[i]] = m.position[i];}
      });
    pub_pos_ = create_publisher<std_msgs::msg::Float64MultiArray>("/control_posicion/commands", 10);
    pub_esf_ = create_publisher<std_msgs::msg::Float64MultiArray>("/control_esfuerzo/commands", 10);
    cliente_ = create_client<SwitchController>("/controller_manager/switch_controller");
  }

  // Publica `mando` en `pub` durante `segundos` (reloj de pared) atendiendo callbacks.
  void mantener(rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub,
                std::vector<double> mando, double segundos, rclcpp::Executor & ex)
  {
    const auto fin = std::chrono::steady_clock::now() + std::chrono::duration<double>(segundos);
    std_msgs::msg::Float64MultiArray msg;
    msg.data = mando;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < fin) {
      pub->publish(msg);
      ex.spin_some();
      std::this_thread::sleep_for(10ms);
    }
  }

  // Desactiva un controlador y activa otro en un único cambio atómico (STRICT).
  // Devuelve los segundos que tarda el servicio, o −1 si falla.
  double cambiar(const std::string & activar, const std::string & desactivar, rclcpp::Executor & ex)
  {
    auto peticion = std::make_shared<SwitchController::Request>();
    peticion->activate_controllers = {activar};
    peticion->deactivate_controllers = {desactivar};
    peticion->strictness = SwitchController::Request::STRICT;   // todo o nada
    peticion->activate_asap = true;
    peticion->timeout = rclcpp::Duration::from_seconds(5.0);
    const auto t0 = std::chrono::steady_clock::now();
    auto futuro = cliente_->async_send_request(peticion);
    if (ex.spin_until_future_complete(futuro, 10s) != rclcpp::FutureReturnCode::SUCCESS ||
      !futuro.get()->ok)
    {
      return -1.0;
    }
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  double error(double q1, double q2) {return std::max(std::abs(q_["hombro"] - q1), std::abs(q_["codo"] - q2));}

  std::map<std::string, double> q_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_pos_, pub_esf_;
  rclcpp::Client<SwitchController>::SharedPtr cliente_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nodo = std::make_shared<CambiarModo>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(nodo);
  const double Q1 = 0.6, Q2 = -0.8;

  if (!nodo->cliente_->wait_for_service(30s)) {
    RCLCPP_ERROR(nodo->get_logger(), "no hay controller_manager");
    return 1;
  }
  while (rclcpp::ok() && nodo->q_.size() < 2) {ex.spin_some(); std::this_thread::sleep_for(20ms);}
  std::this_thread::sleep_for(1s);   // dar tiempo a que los spawners terminen

  // 1. Posición
  nodo->mantener(nodo->pub_pos_, {Q1, Q2}, 4.0, ex);
  const double e1 = nodo->error(Q1, Q2);
  RCLCPP_INFO(nodo->get_logger(), "1. posición: q=(%.3f, %.3f) error=%.4f rad",
    nodo->q_["hombro"], nodo->q_["codo"], e1);

  // 2. Esfuerzo con par cero
  const double t_a = nodo->cambiar("control_esfuerzo", "control_posicion", ex);
  const double hombro_antes = nodo->q_["hombro"];
  nodo->mantener(nodo->pub_esf_, {0.0, 0.0}, 1.0, ex);
  const double caida = hombro_antes - nodo->q_["hombro"];
  RCLCPP_INFO(nodo->get_logger(), "2. esfuerzo (par 0): cambio en %.3f s, el hombro cae %.3f rad en 1 s",
    t_a, caida);

  // 3. De vuelta a posición
  const double t_b = nodo->cambiar("control_posicion", "control_esfuerzo", ex);
  nodo->mantener(nodo->pub_pos_, {Q1, Q2}, 4.0, ex);
  const double e3 = nodo->error(Q1, Q2);
  RCLCPP_INFO(nodo->get_logger(), "3. posición otra vez: cambio en %.3f s, error=%.4f rad", t_b, e3);

  const bool ok = e1 < 0.02 && t_a >= 0 && caida > 0.3 && t_b >= 0 && e3 < 0.02;
  RCLCPP_INFO(nodo->get_logger(), "%s", ok ? "OK" : "FALLO");
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
