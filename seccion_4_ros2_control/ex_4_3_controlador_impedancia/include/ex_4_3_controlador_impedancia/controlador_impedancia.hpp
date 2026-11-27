// =============================================================================
// controlador_impedancia.hpp — controlador de ros2_control (plugin).
//
// Ciclo de vida de un controlador (lo gestiona el controller_manager):
//   on_init       declarar parámetros
//   on_configure  leer parámetros, crear suscripciones
//   command/state_interface_configuration  qué interfaces reclama
//   on_activate   ya tiene las interfaces: inicializar la referencia
//   update        cada ciclo (update_rate): leer estados, escribir mandos
// =============================================================================
#pragma once

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <string>
#include <vector>

namespace impedancia
{

class ControladorImpedancia : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  std::vector<std::string> joints_;
  std::vector<double> rigidez_, amortiguamiento_;
  // La referencia llega por un topic (hilo del executor) y se lee en update()
  // (hilo de tiempo real): el "box" la comparte sin bloquear el tiempo real.
  realtime_tools::RealtimeThreadSafeBox<std::vector<double>> referencia_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_referencia_;
  // Índices en state_interfaces_ / command_interfaces_ de cada joint.
  std::vector<size_t> idx_pos_, idx_vel_, idx_esf_;
};

}  // namespace impedancia
