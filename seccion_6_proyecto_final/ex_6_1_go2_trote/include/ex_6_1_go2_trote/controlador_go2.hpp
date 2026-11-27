// Ejemplo 6.1 — Controlador de locomoción del Go2 sobre MuJoCo (sin ROS).
//
// En cada paso de control:
//   1. Mando (vx, vy, ωz) limitado en valor y en aceleración.
//   2. Lazos PI de velocidad con la velocidad medida del cuerpo (aquí, la verdad de
//      MuJoCo: un estimador perfecto).
//   3. Trote → posición de los cuatro pies en el marco del cuerpo.
//   4. IK analítica de cada pata → ángulos objetivo.
//   5. Par = PD articular (más rígido en apoyo que en vuelo) + compensación de la
//      gravedad en las patas de apoyo: τ = −Jᵀ (0, 0, m g / n_apoyo).
// Los actuadores del Go2 de Menagerie son `motor` (par directo, N·m).
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <string>

#include "ex_6_1_go2_trote/pata_ik.hpp"
#include "ex_6_1_go2_trote/trote.hpp"

namespace go2
{

struct ParametrosControl
{
  ParametrosTrote trote;
  double kp_apoyo = 60.0, kd_apoyo = 3.0;    // N·m/rad, N·m·s/rad (gaitos: go2.yaml)
  double kp_vuelo = 40.0, kd_vuelo = 2.0;
  double compensacion_gravedad = 1.0;        // fracción del peso
  Giro v_max{0.8, 0.4, 1.2};                 // m/s, m/s, rad/s
  Giro acel_max{1.0, 0.8, 2.0};
  LazoPI lazo_vx{0.1, 2.0, 0.6}, lazo_vy{0.1, 2.0, 0.6}, lazo_wz{0.2, 2.0, 1.0};
};

class ControladorGo2
{
public:
  ControladorGo2(const mjModel * m, const ParametrosControl & p = {});

  // Pone el robot de pie (qpos de la pose nominal) a la altura del trote, quieto.
  void colocar_de_pie(const mjModel * m, mjData * d) const;

  // Calcula d->ctrl para el mando (vx, vy, ωz). Llamar antes de mj_step.
  void calcular(const mjModel * m, mjData * d, double dt, const Giro & mando);

  const Trote & trote() const {return trote_;}
  Giro mando_filtrado() const {return mando_;}
  // Velocidad del cuerpo en su propio marco (vx, vy, ωz), de la joint libre.
  Giro velocidad_cuerpo(const mjModel * m, const mjData * d) const;
  int cuerpo() const {return cuerpo_;}

private:
  ParametrosControl p_;
  Trote trote_;
  Giro mando_{0, 0, 0};
  int cuerpo_ = -1;
  double masa_ = 0.0;
  std::array<std::array<int, 3>, kPatas> qadr_{}, dofadr_{}, act_{};
  std::array<int, kPatas> geom_pie_{};
};

}  // namespace go2
