// Ejemplo 6.1 — Nodo: Go2 simulado en MuJoCo, trotando según /cmd_vel.
//
// Un hilo avanza la física (paso de 2 ms) con el controlador de locomoción en cada
// paso y publica, con sellos de tiempo simulado:
//   /clock          rosgraph_msgs/Clock      100 Hz
//   /joint_states   sensor_msgs/JointState   100 Hz  (las 12 articulaciones)
//   /odom           nav_msgs/Odometry         50 Hz  (verdad del simulador)
//   TF odom → base                            50 Hz
// y escucha /cmd_vel (geometry_msgs/Twist): vx, vy y ωz. Sin órdenes durante
// `timeout_mando` segundos, el mando vuelve a cero y el robot se para.
//
// Uso:
//   ros2 run ex_6_1_go2_trote go2_sim --ros-args -p visor:=true
//   ros2 run teleop_twist_keyboard teleop_twist_keyboard     # otra terminal
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_6_1_go2_trote/controlador_go2.hpp"
#include "ex_6_1_go2_trote/visor.hpp"

using namespace std::chrono_literals;

class Go2Sim : public rclcpp::Node
{
public:
  Go2Sim()
  : Node("go2_sim")
  {
    const auto por_defecto = (ament_index_cpp::get_package_share_path("ex_6_1_go2_trote") /
      "mjcf" / "escena_go2.xml").string();
    const auto ruta = declare_parameter<std::string>("modelo", por_defecto);
    factor_ = declare_parameter<double>("factor_tiempo_real", 1.0);
    visor_ = declare_parameter<bool>("visor", false);
    timeout_mando_ = declare_parameter<double>("timeout_mando", 0.5);

    modelo_ = hola_mujoco::cargar_modelo(ruta);
    datos_.reset(mj_makeData(modelo_.get()));
    control_ = std::make_unique<go2::ControladorGo2>(modelo_.get());
    control_->colocar_de_pie(modelo_.get(), datos_.get());
    for (int j = 0; j < modelo_->njnt; ++j) {
      if (modelo_->jnt_type[j] == mjJNT_HINGE) {
        articulaciones_.push_back(j);
        nombres_.push_back(mj_id2name(modelo_.get(), mjOBJ_JOINT, j));
      }
    }
    RCLCPP_INFO(get_logger(), "Go2 cargado: %ld actuadores, %zu articulaciones, paso %.3f s",
      static_cast<long>(modelo_->nu), articulaciones_.size(), modelo_->opt.timestep);

    pub_clock_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    pub_js_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        mando_ = {msg->linear.x, msg->linear.y, msg->angular.z};
        t_mando_ = t_sim_.load();   // el hilo de simulación lo actualiza en cada paso
      });
    hilo_ = std::thread([this]() {bucle();});
  }

  ~Go2Sim() override
  {
    fin_ = true;
    if (hilo_.joinable()) {hilo_.join();}
  }

private:
  void bucle()
  {
    mjModel * m = modelo_.get();
    mjData * d = datos_.get();
    const double dt = m->opt.timestep;
    go2::Visor visor;
    bool con_visor = visor_ && visor.abrir(m, control_->cuerpo(), "Go2 — ejemplo 6.1");
    if (visor_ && !con_visor) {
      RCLCPP_WARN(get_logger(), "No se puede abrir el visor (¿sin GLFW o sin pantalla?)");
    }
    const auto inicio = std::chrono::steady_clock::now();
    long pasos = 0;   // pasos enteros: el tiempo simulado es pasos·dt, sin acumular redondeo
    while (!fin_ && rclcpp::ok()) {
      go2::Giro mando{0, 0, 0};
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (d->time - t_mando_ < timeout_mando_) {mando = mando_;}
      }
      control_->calcular(m, d, dt, mando);
      mj_step(m, d);
      ++pasos;
      t_sim_ = d->time;
      const long ms = std::lround(pasos * dt * 1000.0);
      const rclcpp::Time stamp(static_cast<int64_t>(std::llround(pasos * dt * 1e9)), RCL_ROS_TIME);
      if (ms % 10 == 0) {
        rosgraph_msgs::msg::Clock reloj;
        reloj.clock = stamp;
        pub_clock_->publish(reloj);
        publicar_articulaciones(stamp);
      }
      if (ms % 20 == 0) {publicar_odometria(stamp);}
      if (con_visor && ms % 33 == 0) {
        char texto[96];
        const auto v = control_->velocidad_cuerpo(m, d);
        std::snprintf(texto, sizeof(texto), "t = %.1f s  vx = %.2f m/s  wz = %.2f rad/s  x = %.2f m",
          d->time, v[0], v[2], d->qpos[0]);
        con_visor = visor.dibujar(m, d, texto);
      }
      const auto objetivo = inicio + std::chrono::duration<double>(pasos * dt / factor_);
      std::this_thread::sleep_until(objetivo);
    }
  }

  void publicar_articulaciones(const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = stamp;
    msg.name = nombres_;
    for (const int j : articulaciones_) {
      msg.position.push_back(datos_->qpos[modelo_->jnt_qposadr[j]]);
      msg.velocity.push_back(datos_->qvel[modelo_->jnt_dofadr[j]]);
    }
    pub_js_->publish(msg);
  }

  void publicar_odometria(const rclcpp::Time & stamp)
  {
    const mjtNum * q = datos_->qpos;    // joint libre: x y z qw qx qy qz
    const auto v = control_->velocidad_cuerpo(modelo_.get(), datos_.get());
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base";
    odom.pose.pose.position.x = q[0];
    odom.pose.pose.position.y = q[1];
    odom.pose.pose.position.z = q[2];
    odom.pose.pose.orientation.w = q[3];
    odom.pose.pose.orientation.x = q[4];
    odom.pose.pose.orientation.y = q[5];
    odom.pose.pose.orientation.z = q[6];
    odom.twist.twist.linear.x = v[0];
    odom.twist.twist.linear.y = v[1];
    odom.twist.twist.angular.z = v[2];
    pub_odom_->publish(odom);

    geometry_msgs::msg::TransformStamped t;
    t.header = odom.header;
    t.child_frame_id = "base";
    t.transform.translation.x = q[0];
    t.transform.translation.y = q[1];
    t.transform.translation.z = q[2];
    t.transform.rotation = odom.pose.pose.orientation;
    tf_->sendTransform(t);
  }

  hola_mujoco::ModelPtr modelo_;
  hola_mujoco::DataPtr datos_;
  std::unique_ptr<go2::ControladorGo2> control_;
  std::vector<int> articulaciones_;
  std::vector<std::string> nombres_;
  double factor_ = 1.0, timeout_mando_ = 0.5;
  bool visor_ = false;
  std::mutex mutex_;
  go2::Giro mando_{0, 0, 0};
  double t_mando_ = -1e9;
  std::atomic<double> t_sim_{0.0};
  std::atomic<bool> fin_{false};
  std::thread hilo_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_clock_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_js_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nodo = std::make_shared<Go2Sim>();
  rclcpp::executors::SingleThreadedExecutor ejecutor;
  ejecutor.add_node(nodo);
  ejecutor.spin();
  rclcpp::shutdown();
  return 0;
}
