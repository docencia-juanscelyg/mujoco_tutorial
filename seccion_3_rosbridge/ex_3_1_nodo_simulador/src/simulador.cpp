// Implementación de simulador.hpp.
#include "ex_3_1_nodo_simulador/simulador.hpp"

#include <ament_index_cpp/get_package_share_path.hpp>

#include <stdexcept>

namespace simulador
{

std::string ruta_modelo_brazo()
{
  return (ament_index_cpp::get_package_share_path("ex_3_1_nodo_simulador") / "models" /
         "brazo.xml").string();
}

Simulador::Simulador(const std::string & ruta_mjcf)
: m_(hola_mujoco::cargar_modelo(ruta_mjcf)), d_(mj_makeData(m_.get()))
{
  // Joints de 1 GDL: son las que se publican en sensor_msgs/JointState.
  for (int j = 0; j < m_->njnt; ++j) {
    if (m_->jnt_type[j] == mjJNT_HINGE || m_->jnt_type[j] == mjJNT_SLIDE) {
      nombres_.emplace_back(mj_id2name(m_.get(), mjOBJ_JOINT, j));
      qpos_adr_.push_back(m_->jnt_qposadr[j]);
      dof_adr_.push_back(m_->jnt_dofadr[j]);
    }
  }
  mj_forward(m_.get(), d_.get());       // estado y sensores válidos en t = 0
}

void Simulador::paso()
{
  mj_step(m_.get(), d_.get());
  // mj_step calcula las magnitudes derivadas (xpos, site_xpos, sensores,
  // qfrc_actuator...) con el estado de ANTES de integrar, y luego avanza qpos.
  // Sin esto, se publicaría el qpos nuevo junto a la pose del site de hace un
  // paso: 1 ms de desfase (≈1 mm a 1 m/s). mj_forward las recalcula para el
  // estado actual sin avanzar el tiempo.
  mj_forward(m_.get(), d_.get());
  ++pasos_;
}

void Simulador::fijar_mando(const std::vector<double> & mando)
{
  if (static_cast<int>(mando.size()) != m_->nu) {
    throw std::invalid_argument("el mando debe tener " + std::to_string(m_->nu) + " valores");
  }
  for (int i = 0; i < m_->nu; ++i) {d_->ctrl[i] = mando[i];}
}

std::vector<double> Simulador::posiciones() const
{
  std::vector<double> q;
  for (int a : qpos_adr_) {q.push_back(d_->qpos[a]);}
  return q;
}

std::vector<double> Simulador::velocidades() const
{
  std::vector<double> v;
  for (int a : dof_adr_) {v.push_back(d_->qvel[a]);}
  return v;
}

std::vector<double> Simulador::esfuerzos() const
{
  // qfrc_actuator: fuerza generalizada de todos los actuadores en cada GDL.
  std::vector<double> e;
  for (int a : dof_adr_) {e.push_back(d_->qfrc_actuator[a]);}
  return e;
}

void Simulador::pose_site(const std::string & site, double pos[3], double quat[4]) const
{
  const int id = mj_name2id(m_.get(), mjOBJ_SITE, site.c_str());
  if (id < 0) {throw std::invalid_argument("no existe el site " + site);}
  mju_copy3(pos, d_->site_xpos + 3 * id);
  mju_mat2Quat(quat, d_->site_xmat + 9 * id);   // matriz de rotación → cuaternión
}

}  // namespace simulador
