// Ejemplo 6.1 — Planificador de trote cinemático (sin ROS ni MuJoCo).
//
// Adaptado de GaitController (gaitos_controllers/src/Controllers.cpp) del proyecto
// gaitos, https://github.com/juanscelyg/gaitos, Copyright 2026 Juan S. Cely G.,
// licencia Apache 2.0. Simplificado a cuadrúpedos, sin balanceo lateral ni
// orientación de los pies.
//
// Cada pata recorre un ciclo de periodo T: fase de APOYO (fracción `apoyo` del
// ciclo) y fase de VUELO. En el trote las patas diagonales van en fase
// (FR con RL, FL con RR) y los dos pares, desfasados medio ciclo.
//   - Apoyo: el pie está en el suelo y, visto desde el cuerpo, se mueve con −(v + ω × p).
//   - Vuelo: el pie sigue una cicloide desde donde despegó hasta el punto de apoyo de
//     la heurística de Raibert:
//         p_td = Rz(ω T_ap / 2) · p_nominal + v · T_ap / 2 + k_r · (v_medida − v)
//     (centrar el apoyo bajo la cadera a mitad de la fase de apoyo, más una corrección
//     proporcional al error de velocidad), con altura de paso h·(1 − cos 2πs)/2.
#pragma once

#include <array>

#include "ex_6_1_go2_trote/pata_ik.hpp"

namespace go2
{

struct ParametrosTrote
{
  double periodo = 0.36;         // s
  double apoyo = 0.55;           // fracción del ciclo en el suelo
  double altura_paso = 0.07;     // m
  double altura_cuerpo = 0.27;   // m, cuerpo sobre el centro de los pies
  double ganancia_raibert = 0.03;
  double tiempo_parada = 0.3;    // s con mando nulo antes de pararse
  std::array<double, kPatas> desfases{0.0, 0.5, 0.5, 0.0};   // FR, FL, RR, RL
};

// Velocidad plana del cuerpo: (vx, vy, ωz) en el marco del cuerpo.
using Giro = std::array<double, 3>;

class Trote
{
public:
  explicit Trote(const ParametrosTrote & p = {}, const GeometriaPata & g = {});

  // Avanza dt segundos. `plan`: velocidad que se planifica (mando + realimentación);
  // `medida`: velocidad medida (para el término de Raibert); `mando_nulo`: el
  // usuario no pide moverse (si dura tiempo_parada, las patas se paran al apoyar).
  void actualizar(double dt, const Giro & plan, const Giro & medida, bool mando_nulo);

  const std::array<Vec3, kPatas> & pies() const {return pies_;}         // marco del cuerpo
  const std::array<bool, kPatas> & en_apoyo() const {return apoyo_;}
  bool andando() const {return andando_;}
  Vec3 pie_nominal(int pata) const;
  // Fase del ciclo (0..1) de una pata; 0 si está parada.
  double fase(int pata) const;
  const ParametrosTrote & parametros() const {return p_;}

private:
  ParametrosTrote p_;
  GeometriaPata g_;
  std::array<Vec3, kPatas> pies_{}, despegue_{};
  std::array<bool, kPatas> apoyo_{}, congelada_{};
  double t_fase_ = 0.0;
  double t_quieto_ = 0.0;
  bool andando_ = false;
  bool parando_ = false;
};

// Lazo PI con saturación del integrador (realimentación de velocidad de gaitos:
// compensa el deslizamiento y la flexibilidad de un trote puramente cinemático).
struct LazoPI
{
  double kp = 0.0, ki = 0.0, max_integral = 0.0;
  double integral = 0.0;
  double corregir(double referencia, double medida, double dt);
  void olvidar(double dt);   // el integrador se desvanece con el robot parado
};

// Limita el cambio de `actual` hacia `objetivo` a `max_tasa` por segundo.
double limitar_tasa(double actual, double objetivo, double max_tasa, double dt);

}  // namespace go2
