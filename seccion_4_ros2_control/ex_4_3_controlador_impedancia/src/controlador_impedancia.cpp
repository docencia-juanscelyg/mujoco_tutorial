// Implementación del controlador de impedancia articular.
#include "ex_4_3_controlador_impedancia/controlador_impedancia.hpp"

#include <pluginlib/class_list_macros.hpp>

#include "ex_4_3_controlador_impedancia/ley_impedancia.hpp"

namespace impedancia
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;

CallbackReturn ControladorImpedancia::on_init()
{
  // Se declaran aquí; sus valores llegan del YAML de controladores.
  auto_declare<std::vector<std::string>>("joints", {});
  auto_declare<std::vector<double>>("rigidez", {});
  auto_declare<std::vector<double>>("amortiguamiento", {});
  return CallbackReturn::SUCCESS;
}

CallbackReturn ControladorImpedancia::on_configure(const rclcpp_lifecycle::State &)
{
  joints_ = get_node()->get_parameter("joints").as_string_array();
  rigidez_ = get_node()->get_parameter("rigidez").as_double_array();
  amortiguamiento_ = get_node()->get_parameter("amortiguamiento").as_double_array();
  if (joints_.empty() || rigidez_.size() != joints_.size() ||
    amortiguamiento_.size() != joints_.size())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "joints, rigidez y amortiguamiento deben tener el mismo tamaño");
    return CallbackReturn::ERROR;
  }
  // ~/referencia: posiciones de equilibrio del "muelle" de cada joint.
  sub_referencia_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/referencia", 10, [this](const std_msgs::msg::Float64MultiArray & msg) {
      if (msg.data.size() == joints_.size()) {referencia_.set(msg.data);}
    });
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration ControladorImpedancia::command_interface_configuration() const
{
  // INDIVIDUAL: se piden interfaces concretas "<joint>/<interfaz>".
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {c.names.push_back(j + "/effort");}
  return c;
}

InterfaceConfiguration ControladorImpedancia::state_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {
    c.names.push_back(j + "/position");
    c.names.push_back(j + "/velocity");
  }
  return c;
}

CallbackReturn ControladorImpedancia::on_activate(const rclcpp_lifecycle::State &)
{
  // Localizar cada interfaz por nombre (no suponer el orden del vector).
  auto buscar = [](auto & interfaces, const std::string & nombre) -> size_t {
      for (size_t i = 0; i < interfaces.size(); ++i) {
        if (interfaces[i].get_name() == nombre) {return i;}
      }
      throw std::runtime_error("falta la interfaz " + nombre);
    };
  idx_pos_.clear(); idx_vel_.clear(); idx_esf_.clear();
  std::vector<double> q0;
  for (const auto & j : joints_) {
    idx_pos_.push_back(buscar(state_interfaces_, j + "/position"));
    idx_vel_.push_back(buscar(state_interfaces_, j + "/velocity"));
    idx_esf_.push_back(buscar(command_interfaces_, j + "/effort"));
    q0.push_back(state_interfaces_[idx_pos_.back()].get_optional<double>().value_or(0.0));
  }
  // Al activar, la referencia es la posición actual: el robot no da un salto.
  referencia_.set(q0);
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type ControladorImpedancia::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  std::vector<double> q(joints_.size()), qd(joints_.size());
  for (size_t i = 0; i < joints_.size(); ++i) {
    q[i] = state_interfaces_[idx_pos_[i]].get_optional<double>().value_or(q[i]);
    qd[i] = state_interfaces_[idx_vel_[i]].get_optional<double>().value_or(0.0);
  }
  const std::vector<double> q_ref = referencia_.get();
  const std::vector<double> tau = calcular_par(rigidez_, amortiguamiento_, q_ref, q, qd);
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (!command_interfaces_[idx_esf_[i]].set_value(tau[i])) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "no se pudo escribir el par de %s", joints_[i].c_str());
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace impedancia

// Registra la clase como plugin de tipo controller_interface::ControllerInterface.
PLUGINLIB_EXPORT_CLASS(impedancia::ControladorImpedancia, controller_interface::ControllerInterface)
