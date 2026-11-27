// Ejemplo 6.1 — Controlador de locomoción del Go2 (ver controlador_go2.hpp).
#include "ex_6_1_go2_trote/controlador_go2.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace go2
{

namespace
{
constexpr const char * kArticulacion[3] = {"hip", "thigh", "calf"};

int id_o_error(const mjModel * m, mjtObj tipo, const std::string & nombre)
{
  const int id = mj_name2id(m, tipo, nombre.c_str());
  if (id < 0) {throw std::runtime_error("No existe '" + nombre + "' en el modelo");}
  return id;
}
}  // namespace

ControladorGo2::ControladorGo2(const mjModel * m, const ParametrosControl & p)
: p_(p), trote_(p.trote)
{
  cuerpo_ = id_o_error(m, mjOBJ_BODY, "base");
  masa_ = m->body_subtreemass[cuerpo_];
  for (int l = 0; l < kPatas; ++l) {
    const std::string pata = kNombrePata[l];
    for (int k = 0; k < 3; ++k) {
      const int j = id_o_error(m, mjOBJ_JOINT, pata + "_" + kArticulacion[k] + "_joint");
      qadr_[l][k] = m->jnt_qposadr[j];
      dofadr_[l][k] = m->jnt_dofadr[j];
      act_[l][k] = id_o_error(m, mjOBJ_ACTUATOR, pata + "_" + kArticulacion[k]);
    }
    // El pie: la esfera de colisión del cuerpo <pata>_calf (clase "foot" en go2.xml).
    const int pierna = id_o_error(m, mjOBJ_BODY, pata + "_calf");
    geom_pie_[l] = -1;
    for (int g = 0; g < m->ngeom; ++g) {
      if (m->geom_bodyid[g] == pierna && m->geom_type[g] == mjGEOM_SPHERE) {geom_pie_[l] = g;}
    }
    if (geom_pie_[l] < 0) {throw std::runtime_error("No encuentro la esfera del pie " + pata);}
  }
}

void ControladorGo2::colocar_de_pie(const mjModel * m, mjData * d) const
{
  mj_resetData(m, d);
  for (int l = 0; l < kPatas; ++l) {
    const Vec3 q = ik_pata(l, trote_.pie_nominal(l));
    for (int k = 0; k < 3; ++k) {d->qpos[qadr_[l][k]] = q[k];}
  }
  // Base: los pies (esferas de 2.2 cm de radio) apenas tocando el suelo.
  const double radio_pie = m->geom_size[geom_pie_[0] * 3];
  d->qpos[2] = p_.trote.altura_cuerpo + radio_pie + 0.002;
  mj_forward(m, d);
}

Giro ControladorGo2::velocidad_cuerpo(const mjModel *, const mjData * d) const
{
  // Joint libre: qvel[0:3] = velocidad lineal en el MUNDO; qvel[3:6] = angular en el
  // marco del CUERPO. La lineal se pasa al cuerpo con Rᵀ (xmat es R fila a fila).
  const mjtNum * r = d->xmat + 9 * cuerpo_;
  const double vx = r[0] * d->qvel[0] + r[3] * d->qvel[1] + r[6] * d->qvel[2];
  const double vy = r[1] * d->qvel[0] + r[4] * d->qvel[1] + r[7] * d->qvel[2];
  return {vx, vy, d->qvel[5]};
}

void ControladorGo2::calcular(const mjModel * m, mjData * d, double dt, const Giro & mando)
{
  // --- 1. Mando limitado en valor y aceleración -------------------------------
  for (int i = 0; i < 3; ++i) {
    const double objetivo = std::clamp(mando[i], -p_.v_max[i], p_.v_max[i]);
    mando_[i] = limitar_tasa(mando_[i], objetivo, p_.acel_max[i], dt);
  }
  const bool nulo = std::hypot(mando[0], mando[1], mando[2]) < 1e-3 &&
    std::hypot(mando_[0], mando_[1], mando_[2]) < 1e-3;

  // --- 2. Realimentación de velocidad ------------------------------------------
  const Giro medida = velocidad_cuerpo(m, d);
  Giro plan = mando_;
  if (trote_.andando() && !nulo) {
    plan[0] += p_.lazo_vx.corregir(mando_[0], medida[0], dt);
    plan[1] += p_.lazo_vy.corregir(mando_[1], medida[1], dt);
    plan[2] += p_.lazo_wz.corregir(mando_[2], medida[2], dt);
  } else {
    p_.lazo_vx.olvidar(dt);
    p_.lazo_vy.olvidar(dt);
    p_.lazo_wz.olvidar(dt);
  }

  // --- 3. Trote: pies en el marco del cuerpo -----------------------------------
  trote_.actualizar(dt, plan, medida, nulo);
  const auto & apoyo = trote_.en_apoyo();
  const int n_apoyo = static_cast<int>(std::count(apoyo.begin(), apoyo.end(), true));

  // --- 4 y 5. IK + PD + compensación de gravedad -------------------------------
  std::vector<mjtNum> jac(3 * m->nv);
  for (int l = 0; l < kPatas; ++l) {
    const Vec3 q = ik_pata(l, trote_.pies()[l]);
    const double kp = apoyo[l] ? p_.kp_apoyo : p_.kp_vuelo;
    const double kd = apoyo[l] ? p_.kd_apoyo : p_.kd_vuelo;
    std::array<double, 3> tau{};
    for (int k = 0; k < 3; ++k) {
      tau[k] = kp * (q[k] - d->qpos[qadr_[l][k]]) - kd * d->qvel[dofadr_[l][k]];
    }
    if (apoyo[l] && n_apoyo > 0 && p_.compensacion_gravedad > 0.0) {
      // Fuerza que el suelo debe hacer sobre este pie: (0, 0, m g / n). El par que la
      // produce en reposo es τ = −Jᵀ F (J: jacobiano de posición del pie, mundo).
      const int g = geom_pie_[l];
      mj_jac(m, d, jac.data(), nullptr, d->geom_xpos + 3 * g, m->geom_bodyid[g]);
      const double fz = p_.compensacion_gravedad * masa_ * 9.81 / n_apoyo;
      for (int k = 0; k < 3; ++k) {
        tau[k] -= jac[2 * m->nv + dofadr_[l][k]] * fz;   // fila z de J
      }
    }
    for (int k = 0; k < 3; ++k) {
      const int a = act_[l][k];
      d->ctrl[a] = std::clamp(tau[k], m->actuator_ctrlrange[2 * a], m->actuator_ctrlrange[2 * a + 1]);
    }
  }
}

}  // namespace go2
