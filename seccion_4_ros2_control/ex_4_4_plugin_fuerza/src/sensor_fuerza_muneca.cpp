// =============================================================================
// Ejemplo 4.4 — Plugin de mujoco_ros2_control: sensor de fuerza/par de muñeca.
//
// Los plugins amplían mujoco_ros2_control sin tocar su código. Este lee los
// sensores <force> y <torque> del MJCF, los gira al marco del MUNDO y los
// publica como geometry_msgs/WrenchStamped.
//
// Parámetros (prefijo mujoco_plugins.<nombre_del_plugin>.):
//   sensor        nombre base en el MJCF (se leen <sensor>_force y <sensor>_torque)
//   topic         topic de salida. Uno relativo cuelga del nodo del plugin, cuyo
//                 espacio de nombres es el nombre de la instancia (p. ej.
//                 /sensor_muneca/fuerza_muneca); uno absoluto ("/fuerza_muneca"), no.
//   expresar_en   "mundo" (se gira con la orientación del site) o "sensor" (tal cual,
//                 en el marco del site)
//   frame_id      marco del mensaje (por defecto mundo); con "sensor", un marco TF
//                 que coincida con el site (p. ej. el link "muneca" del URDF)
//   publish_rate  Hz (por defecto 100)
// =============================================================================
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <mujoco/mujoco.h>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <string>

namespace sensor_fuerza
{

class SensorFuerzaMuneca : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel * model, mjData * /*data*/) override
  {
    node_ = node;
    // Los parámetros de cada plugin cuelgan de mujoco_plugins.<su nombre>.
    const std::string prefijo = "mujoco_plugins." + node_->get_sub_namespace() + ".";
    const std::string sensor = leer<std::string>(prefijo + "sensor", "muneca");
    const std::string topic = leer<std::string>(prefijo + "topic", "fuerza_muneca");
    frame_id_ = leer<std::string>(prefijo + "frame_id", "mundo");
    en_mundo_ = leer<std::string>(prefijo + "expresar_en", "mundo") == "mundo";
    periodo_ = 1.0 / leer<double>(prefijo + "publish_rate", 100.0);

    // Localizar los dos sensores y el site sobre el que están.
    const int id_f = mj_name2id(model, mjOBJ_SENSOR, (sensor + "_force").c_str());
    const int id_t = mj_name2id(model, mjOBJ_SENSOR, (sensor + "_torque").c_str());
    if (id_f < 0 || id_t < 0) {
      RCLCPP_ERROR(node_->get_logger(), "faltan los sensores %s_force / %s_torque", sensor.c_str(),
        sensor.c_str());
      return false;
    }
    adr_fuerza_ = model->sensor_adr[id_f];
    adr_par_ = model->sensor_adr[id_t];
    site_ = model->sensor_objid[id_f];      // el site al que está unido el sensor

    pub_ = node_->create_publisher<geometry_msgs::msg::WrenchStamped>(topic, 10);
    RCLCPP_INFO(node_->get_logger(), "SensorFuerzaMuneca: %s → %s (%s, en marco %s) a %.0f Hz",
      sensor.c_str(), topic.c_str(), frame_id_.c_str(), en_mundo_ ? "del mundo" : "del sensor",
      1.0 / periodo_);
    return true;
  }

  // update_read: hilo de control, una vez por ciclo de read(). `data` solo tiene
  // al día el estado de control (qpos, sensordata...); lo derivado está viejo.
  void update_read(const mjModel * model, mjData * data) override
  {
    // Tolerancia de medio microsegundo: con ciclos de 5 ms, la resta da 0.00999…
    // por redondeo y, sin ella, se saltaría un ciclo (publicaría a 66 Hz, no a 100).
    if (data->time - ultimo_ < periodo_ - 5e-7) {return;}
    ultimo_ = data->time;
    // site_xmat depende de qpos: mj_kinematics lo recalcula en esta copia.
    mj_kinematics(model, data);
    mjtNum f[3], t[3];
    if (en_mundo_) {
      const mjtNum * r = data->site_xmat + 9 * site_;
      mju_mulMatVec3(f, r, data->sensordata + adr_fuerza_);   // marco del site → mundo
      mju_mulMatVec3(t, r, data->sensordata + adr_par_);
    } else {
      mju_copy3(f, data->sensordata + adr_fuerza_);           // tal cual: marco del site
      mju_copy3(t, data->sensordata + adr_par_);
    }

    geometry_msgs::msg::WrenchStamped msg;
    const int64_t ns = static_cast<int64_t>(data->time * 1e9);
    msg.header.stamp = rclcpp::Time(ns, RCL_ROS_TIME);
    msg.header.frame_id = frame_id_;
    msg.wrench.force.x = f[0];
    msg.wrench.force.y = f[1];
    msg.wrench.force.z = f[2];
    msg.wrench.torque.x = t[0];
    msg.wrench.torque.y = t[1];
    msg.wrench.torque.z = t[2];
    pub_->publish(msg);
  }

  void cleanup() override
  {
    pub_.reset();
    node_.reset();
  }

private:
  template<typename T>
  T leer(const std::string & nombre, const T & por_defecto)
  {
    if (!node_->has_parameter(nombre)) {node_->declare_parameter(nombre, por_defecto);}
    return node_->get_parameter(nombre).get_value<T>();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr pub_;
  std::string frame_id_;
  bool en_mundo_ = true;
  double periodo_ = 0.01, ultimo_ = -1.0;
  int adr_fuerza_ = 0, adr_par_ = 0, site_ = 0;
};

}  // namespace sensor_fuerza

PLUGINLIB_EXPORT_CLASS(sensor_fuerza::SensorFuerzaMuneca,
  mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
