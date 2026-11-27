// Ejemplo 5.1 — Pick & place con MoveIt 2 sobre el Panda simulado en MuJoCo.
//
// 1. Lee la pose REAL del cubo de /estado_objetos (plugin FreeJointStatePublisher
//    de mujoco_ros2_control): la "percepción" la da el simulador.
// 2. Añade la mesa y el cubo a la escena de planificación de MoveIt.
// 3. Ejecuta la secuencia de plan_agarre.hpp con MoveGroupInterface:
//    tramos libres con OMPL y tramos rectos con computeCartesianPath.
//    La pinza se manda por /panda_hand_controller/commands.
// 4. Mide dónde ha quedado el cubo en MuJoCo y sale con 0 si está a < 2 cm del destino.
//
// Uso (lo arranca pick_place.launch.py, que le pasa robot_description y SRDF):
//   ros2 run ex_5_1_moveit_pick_place pick_place --ros-args -p destino:="[0.5, 0.2]"
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <mujoco_ros2_control_msgs/msg/free_joint_state_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "ex_5_1_moveit_pick_place/plan_agarre.hpp"

using namespace std::chrono_literals;
using moveit::planning_interface::MoveGroupInterface;
using mujoco_ros2_control_msgs::msg::FreeJointStateArray;

namespace
{

geometry_msgs::msg::Pose a_pose(const ex_5_1::PoseMano & p)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = p.posicion.x;
  pose.position.y = p.posicion.y;
  pose.position.z = p.posicion.z;
  pose.orientation.x = p.cuaternion[0];
  pose.orientation.y = p.cuaternion[1];
  pose.orientation.z = p.cuaternion[2];
  pose.orientation.w = p.cuaternion[3];
  return pose;
}

moveit_msgs::msg::CollisionObject caja(const std::string & id, const std::string & marco,
                                       double x, double y, double z,
                                       double lx, double ly, double lz)
{
  moveit_msgs::msg::CollisionObject obj;
  obj.id = id;
  obj.header.frame_id = marco;
  shape_msgs::msg::SolidPrimitive forma;
  forma.type = shape_msgs::msg::SolidPrimitive::BOX;
  forma.dimensions = {lx, ly, lz};          // lados completos (no semilados)
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  obj.primitives.push_back(forma);
  obj.primitive_poses.push_back(pose);
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  return obj;
}

}  // namespace

class PickPlace
{
public:
  explicit PickPlace(const rclcpp::Node::SharedPtr & nodo)
  : nodo_(nodo), log_(nodo->get_logger())
  {
    // Parámetros de la escena: deben coincidir con scripts/generar_escena_panda.py.
    destino_ = nodo_->get_parameter_or<std::vector<double>>("destino", {0.5, 0.2});
    mesa_ = nodo_->get_parameter_or<std::vector<double>>(
      "mesa", {0.5, 0.0, 0.1, 0.5, 0.8, 0.2});   // centro (x, y, z) y lados (x, y, z)
    lado_cubo_ = nodo_->get_parameter_or<double>("lado_cubo", 0.04);

    sub_ = nodo_->create_subscription<FreeJointStateArray>(
      "/estado_objetos", 10, [this](FreeJointStateArray::ConstSharedPtr msg) {
        for (const auto & obj : msg->free_joints) {
          if (obj.name == "cubo") {
            std::lock_guard<std::mutex> lock(mutex_);
            cubo_ = ex_5_1::Punto{obj.pose.pose.position.x, obj.pose.pose.position.y,
              obj.pose.pose.position.z};
          }
        }
      });
    pinza_ = nodo_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/panda_hand_controller/commands", 10);
  }

  int ejecutar()
  {
    // --- 1. Percepción: pose del cubo en MuJoCo ----------------------------------
    const auto cubo = esperar_cubo(30s);
    if (!cubo) {
      RCLCPP_ERROR(log_, "No llega /estado_objetos");
      return 2;
    }
    RCLCPP_INFO(log_, "Cubo en (%.3f, %.3f, %.3f)", cubo->x, cubo->y, cubo->z);
    const ex_5_1::Punto destino{destino_[0], destino_[1], cubo->z};

    // --- 2. MoveGroupInterface y escena de planificación -------------------------
    MoveGroupInterface brazo(nodo_, "panda_arm");
    brazo.setEndEffectorLink("panda_hand");        // las poses son de panda_hand
    brazo.setPoseReferenceFrame("panda_link0");    // = mundo de MuJoCo
    brazo.setPlanningTime(5.0);
    brazo.setNumPlanningAttempts(5);
    brazo.setMaxVelocityScalingFactor(0.4);
    brazo.setMaxAccelerationScalingFactor(0.4);

    moveit::planning_interface::PlanningSceneInterface escena;
    escena.applyCollisionObjects({
      caja("mesa", "panda_link0", mesa_[0], mesa_[1], mesa_[2], mesa_[3], mesa_[4], mesa_[5]),
      caja("cubo", "panda_link0", cubo->x, cubo->y, cubo->z, lado_cubo_, lado_cubo_, lado_cubo_)});

    // --- 3. Secuencia -------------------------------------------------------------
    const auto etapas = ex_5_1::etapas_pick_place(*cubo, destino);
    const auto t0 = std::chrono::steady_clock::now();
    mover_pinza(0.04);                               // abierta
    if (!ir_a_nombrada(brazo, "ready")) {return 1;}
    for (const auto & etapa : etapas) {
      bool ok = etapa.cartesiana ? ir_en_linea_recta(brazo, etapa) : planificar_y_ir(brazo, etapa);
      if (!ok) {
        RCLCPP_ERROR(log_, "Falla la etapa '%s'", etapa.nombre.c_str());
        return 1;
      }
      if (etapa.nombre == "agarre") {
        mover_pinza(0.0);                            // cerrar: el cubo frena los dedos
        // Desde ahora MoveIt considera el cubo parte de la mano: los dedos pueden
        // tocarlo y se tiene en cuenta en las colisiones del resto del brazo.
        brazo.attachObject("cubo", "panda_hand", {"panda_leftfinger", "panda_rightfinger"});
      } else if (etapa.nombre == "colocar") {
        mover_pinza(0.04);
        brazo.detachObject("cubo");
      }
    }
    if (!ir_a_nombrada(brazo, "ready")) {return 1;}
    const double duracion = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    // --- 4. Resultado medido en el simulador -------------------------------------
    std::this_thread::sleep_for(1s);                 // que se asiente y llegue un mensaje nuevo
    const auto cubo_final = esperar_cubo(5s);
    if (!cubo_final) {
      RCLCPP_ERROR(log_, "No llega /estado_objetos al final");
      return 2;
    }
    const double error = std::hypot(cubo_final->x - destino.x, cubo_final->y - destino.y);
    RCLCPP_INFO(log_, "Cubo final en (%.3f, %.3f, %.3f): error al destino %.1f mm, altura %.1f mm "
                "sobre la inicial; tarea %.1f s", cubo_final->x, cubo_final->y, cubo_final->z, error * 1000,
                (cubo_final->z - cubo->z) * 1000, duracion);
    return error < 0.02 && std::abs(cubo_final->z - cubo->z) < 0.005 ? 0 : 1;
  }

private:
  std::optional<ex_5_1::Punto> esperar_cubo(std::chrono::seconds plazo)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cubo_.reset();                                 // forzar un mensaje nuevo
    }
    const auto fin = std::chrono::steady_clock::now() + plazo;
    while (std::chrono::steady_clock::now() < fin && rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cubo_) {return cubo_;}
      }
      std::this_thread::sleep_for(50ms);
    }
    return std::nullopt;
  }

  void mover_pinza(double apertura)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {apertura};
    pinza_->publish(msg);
    std::this_thread::sleep_for(1500ms);            // tiempo para que los dedos lleguen / aprieten
    RCLCPP_INFO(log_, "Pinza → %.3f m", apertura);
  }

  bool ir_a_nombrada(MoveGroupInterface & brazo, const std::string & nombre)
  {
    brazo.setNamedTarget(nombre);                    // group_state del SRDF
    return brazo.move() == moveit::core::MoveItErrorCode::SUCCESS;
  }

  bool planificar_y_ir(MoveGroupInterface & brazo, const ex_5_1::Etapa & etapa)
  {
    brazo.setPoseTarget(a_pose(etapa.pose));
    MoveGroupInterface::Plan plan;
    if (brazo.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {return false;}
    RCLCPP_INFO(log_, "%-15s OMPL: %zu puntos, %.2f s", etapa.nombre.c_str(),
                plan.trajectory.joint_trajectory.points.size(),
                rclcpp::Duration(plan.trajectory.joint_trajectory.points.back().time_from_start)
                .seconds());
    return brazo.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  bool ir_en_linea_recta(MoveGroupInterface & brazo, const ex_5_1::Etapa & etapa)
  {
    // Tramo corto y conocido: sin comprobar colisiones, porque los dedos tienen que
    // llegar a tocar el cubo (o la mesa queda a pocos milímetros al soltarlo).
    moveit_msgs::msg::RobotTrajectory trayectoria;
    const double fraccion = brazo.computeCartesianPath(
      {a_pose(etapa.pose)}, 0.005, trayectoria, false);
    RCLCPP_INFO(log_, "%-15s cartesiana: %.0f %% del camino, %zu puntos", etapa.nombre.c_str(),
                fraccion * 100, trayectoria.joint_trajectory.points.size());
    if (fraccion < 0.99) {return false;}
    return brazo.execute(trayectoria) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  rclcpp::Node::SharedPtr nodo_;
  rclcpp::Logger log_;
  std::vector<double> destino_, mesa_;
  double lado_cubo_;
  std::mutex mutex_;
  std::optional<ex_5_1::Punto> cubo_;
  rclcpp::Subscription<FreeJointStateArray>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pinza_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // automatically_declare_parameters_from_overrides: MoveGroupInterface lee
  // robot_description, robot_description_semantic, etc. de los parámetros del nodo.
  auto nodo = rclcpp::Node::make_shared(
    "pick_place", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  // MoveGroupInterface necesita que el nodo se esté atendiendo (estado del robot,
  // acciones de move_group): un executor en otro hilo.
  rclcpp::executors::SingleThreadedExecutor ejecutor;
  ejecutor.add_node(nodo);
  std::thread hilo([&ejecutor]() {ejecutor.spin();});

  int codigo = PickPlace(nodo).ejecutar();

  ejecutor.cancel();
  hilo.join();
  rclcpp::shutdown();
  return codigo;
}
