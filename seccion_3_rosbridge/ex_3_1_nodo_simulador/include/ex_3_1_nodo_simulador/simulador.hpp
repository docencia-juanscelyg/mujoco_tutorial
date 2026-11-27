// =============================================================================
// simulador.hpp — simulación MuJoCo a paso fijo, SIN ROS.
//
// El nodo ROS (nodo_simulador.cpp) solo envuelve esta clase: decide CUÁNDO
// llamar a paso() (tiempo real o lo más rápido posible) y publica el estado.
// Separarlo así permite comprobar con gtest que la física es determinista:
// con los mismos mandos, el mismo resultado, bit a bit.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

#include "ex_0_4_hola_mujoco/simulacion.hpp"

namespace simulador
{

// Ruta a share/ex_3_1_nodo_simulador/models/brazo.xml.
std::string ruta_modelo_brazo();

class Simulador
{
public:
  explicit Simulador(const std::string & ruta_mjcf);

  // Avanza un paso de m->opt.timestep con el mando actual.
  void paso();

  // Mando de los actuadores (d->ctrl). Lanza std::invalid_argument si el tamaño no es nu.
  void fijar_mando(const std::vector<double> & mando);

  double tiempo() const {return d_->time;}
  double dt() const {return m_->opt.timestep;}
  long pasos() const {return pasos_;}

  // Nombres y estado de las joints de 1 GDL (bisagras y correderas), en el orden del modelo.
  const std::vector<std::string> & nombres_joints() const {return nombres_;}
  std::vector<double> posiciones() const;
  std::vector<double> velocidades() const;
  std::vector<double> esfuerzos() const;   // fuerza de los actuadores en cada joint

  // Pose global (posición y cuaternión w, x, y, z) de un site.
  void pose_site(const std::string & site, double pos[3], double quat[4]) const;

  const mjModel * modelo() const {return m_.get();}
  const mjData * datos() const {return d_.get();}

private:
  hola_mujoco::ModelPtr m_;
  hola_mujoco::DataPtr d_;
  std::vector<std::string> nombres_;
  std::vector<int> qpos_adr_, dof_adr_;
  long pasos_ = 0;
};

}  // namespace simulador
