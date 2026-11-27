// =============================================================================
// Ejemplo 3.1 — Nodo simulador: MuJoCo a paso fijo publicando en ROS 2.
//
// Un hilo de simulación avanza la física a paso fijo (1 ms) y:
//   - publica /clock en CADA paso (tiempo de simulación para use_sim_time);
//   - publica /joint_states cada `periodo_estado` s de tiempo SIMULADO (10 ms);
//   - opcionalmente publica TF mundo → mujoco/<site> (lo usa el ejemplo 3.2);
//   - aplica el último mando recibido en /comandos (std_msgs/Float64MultiArray).
//
// Ritmo (parámetro factor_tiempo_real):
//   1.0 → tiempo real; 2.0 → el doble de rápido; 0 → lo más rápido posible.
// La física NO depende del ritmo: siempre 1 ms por paso (determinista).
//
//   ros2 run ex_3_1_nodo_simulador nodo_simulador
//   ros2 run ex_3_1_nodo_simulador nodo_simulador --ros-args -p factor_tiempo_real:=0.0
// =============================================================================
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ex_3_1_nodo_simulador/simulador.hpp"

using namespace std::chrono_literals;

class NodoSimulador : public rclcpp::Node
{
public:
  NodoSimulador()
  : Node("simulador")
  {
    // --- Parámetros --------------------------------------------------------------
    const std::string modelo = declare_parameter("modelo", simulador::ruta_modelo_brazo());
    factor_ = declare_parameter("factor_tiempo_real", 1.0);
    periodo_estado_ = declare_parameter("periodo_estado", 0.01);
    sites_tf_ = declare_parameter("sites_tf", std::vector<std::string>{});
    marco_mundo_ = declare_parameter("marco_mundo", std::string("mundo"));

    sim_ = std::make_unique<simulador::Simulador>(modelo);
    pasos_por_estado_ = std::max(1L, std::lround(periodo_estado_ / sim_->dt()));

    // --- Comunicaciones ----------------------------------------------------------
    // /clock: QoS de reloj (best effort, profundidad 1), la habitual en ROS 2.
    pub_reloj_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    pub_estado_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_mando_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "comandos", 10, [this](const std_msgs::msg::Float64MultiArray & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        try {
          sim_->fijar_mando(msg.data);
        } catch (const std::invalid_argument & e) {
          RCLCPP_WARN(get_logger(), "mando ignorado: %s", e.what());
        }
      });

    RCLCPP_INFO(get_logger(), "modelo %s: dt=%.4f s, joint_states cada %ld pasos, factor %.2f",
      modelo.c_str(), sim_->dt(), pasos_por_estado_, factor_);
    hilo_ = std::thread([this]() {bucle();});
  }

  ~NodoSimulador() override
  {
    fin_ = true;
    if (hilo_.joinable()) {hilo_.join();}
  }

private:
  // Hilo de simulación: separado del executor de ROS para no depender de su
  // planificación. Los callbacks (mandos) corren en el executor; el mutex
  // protege al simulador.
  void bucle()
  {
    using Reloj = std::chrono::steady_clock;
    const auto inicio = Reloj::now();
    while (!fin_ && rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        sim_->paso();
        publicar_reloj();
        if (sim_->pasos() % pasos_por_estado_ == 0) {publicar_estado();}
      }
      // Ritmo: dormir hasta que el reloj de pared alcance t_sim / factor.
      if (factor_ > 0.0) {
        const auto objetivo = inicio + std::chrono::duration_cast<Reloj::duration>(
          std::chrono::duration<double>(sim_->tiempo() / factor_));
        std::this_thread::sleep_until(objetivo);
      }
    }
  }

  rclcpp::Time tiempo_ros() const
  {
    // Construir el tiempo a partir del número de pasos (entero) evita acumular
    // el redondeo de sumar dt muchas veces.
    const int64_t ns = sim_->pasos() * std::llround(sim_->dt() * 1e9);
    return rclcpp::Time(ns, RCL_ROS_TIME);
  }

  void publicar_reloj()
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock = tiempo_ros();
    pub_reloj_->publish(msg);
  }

  void publicar_estado()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = tiempo_ros();
    msg.name = sim_->nombres_joints();
    msg.position = sim_->posiciones();
    msg.velocity = sim_->velocidades();
    msg.effort = sim_->esfuerzos();
    pub_estado_->publish(msg);

    for (const auto & site : sites_tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = msg.header.stamp;
      t.header.frame_id = marco_mundo_;
      t.child_frame_id = "mujoco/" + site;
      double p[3], q[4];
      sim_->pose_site(site, p, q);
      t.transform.translation.x = p[0];
      t.transform.translation.y = p[1];
      t.transform.translation.z = p[2];
      t.transform.rotation.w = q[0];
      t.transform.rotation.x = q[1];
      t.transform.rotation.y = q[2];
      t.transform.rotation.z = q[3];
      tf_->sendTransform(t);
    }
  }

  std::unique_ptr<simulador::Simulador> sim_;
  double factor_, periodo_estado_;
  long pasos_por_estado_;
  std::vector<std::string> sites_tf_;
  std::string marco_mundo_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_reloj_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_estado_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_mando_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::mutex mutex_;
  std::thread hilo_;
  std::atomic<bool> fin_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nodo = std::make_shared<NodoSimulador>();
  rclcpp::spin(nodo);
  rclcpp::shutdown();
  return 0;
}
