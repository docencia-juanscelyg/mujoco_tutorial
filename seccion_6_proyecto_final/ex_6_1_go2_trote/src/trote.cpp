// Ejemplo 6.1 — Planificador de trote (adaptado de gaitos, Apache 2.0; ver trote.hpp).
#include "ex_6_1_go2_trote/trote.hpp"

#include <algorithm>
#include <cmath>

namespace go2
{

Trote::Trote(const ParametrosTrote & p, const GeometriaPata & g)
: p_(p), g_(g)
{
  for (int l = 0; l < kPatas; ++l) {
    pies_[l] = pie_nominal(l);
    despegue_[l] = pies_[l];
    apoyo_[l] = true;
    congelada_[l] = true;
  }
}

Vec3 Trote::pie_nominal(int pata) const
{
  // Bajo el muslo, a la altura del cuerpo: la pose de "de pie".
  const Vec3 c = posicion_cadera(pata, g_);
  return {c[0], c[1] + lado(pata) * g_.d_muslo, -p_.altura_cuerpo};
}

double Trote::fase(int pata) const
{
  if (congelada_[pata]) {return 0.0;}
  return std::fmod(t_fase_ / p_.periodo + p_.desfases[pata], 1.0);
}

void Trote::actualizar(double dt, const Giro & plan, const Giro & medida, bool mando_nulo)
{
  // --- Arranque y parada ------------------------------------------------------
  if (!mando_nulo) {
    t_quieto_ = 0.0;
    parando_ = false;
    if (!andando_) {               // empieza el ciclo con todas las patas a la vez
      andando_ = true;
      t_fase_ = 0.0;
      congelada_.fill(false);
    }
  } else if (andando_) {
    t_quieto_ += dt;
    parando_ = t_quieto_ > p_.tiempo_parada;
  }
  if (andando_) {t_fase_ += dt;}

  const double vx = plan[0], vy = plan[1], wz = plan[2];
  const double t_apoyo = p_.apoyo * p_.periodo;
  const double suelo = -p_.altura_cuerpo;

  for (int l = 0; l < kPatas; ++l) {
    const double phi = fase(l);
    const bool apoyo = congelada_[l] || phi < p_.apoyo;
    if (parando_ && apoyo) {congelada_[l] = true;}      // se queda en el suelo
    if (!apoyo && apoyo_[l]) {despegue_[l] = pies_[l];}  // acaba de despegar
    apoyo_[l] = apoyo;
    Vec3 & pie = pies_[l];
    if (apoyo) {
      // El pie está quieto en el mundo: visto desde el cuerpo se mueve con −(v + ω × p).
      const double x = pie[0], y = pie[1];
      pie[0] = x - (vx - wz * y) * dt;
      pie[1] = y - (vy + wz * x) * dt;
      pie[2] = suelo;
    } else {
      const double s = (phi - p_.apoyo) / (1.0 - p_.apoyo);   // 0..1 dentro del vuelo
      const Vec3 n = pie_nominal(l);
      const double a = 0.5 * wz * t_apoyo;                     // giro durante medio apoyo
      const double td_x = std::cos(a) * n[0] - std::sin(a) * n[1] + 0.5 * t_apoyo * vx +
        p_.ganancia_raibert * (medida[0] - vx);
      const double td_y = std::sin(a) * n[0] + std::cos(a) * n[1] + 0.5 * t_apoyo * vy +
        p_.ganancia_raibert * (medida[1] - vy);
      // Cicloide: velocidad nula al despegar y al apoyar.
      const double c = s - std::sin(2.0 * M_PI * s) / (2.0 * M_PI);
      pie[0] = despegue_[l][0] + (td_x - despegue_[l][0]) * c;
      pie[1] = despegue_[l][1] + (td_y - despegue_[l][1]) * c;
      pie[2] = suelo + 0.5 * p_.altura_paso * (1.0 - std::cos(2.0 * M_PI * s));
    }
  }
  if (parando_ && std::all_of(congelada_.begin(), congelada_.end(), [](bool c) {return c;})) {
    andando_ = false;
    parando_ = false;
  }
}

double LazoPI::corregir(double referencia, double medida, double dt)
{
  const double error = referencia - medida;
  integral = std::clamp(integral + ki * error * dt, -max_integral, max_integral);
  return kp * error + integral;
}

void LazoPI::olvidar(double dt) {integral *= std::max(0.0, 1.0 - 5.0 * dt);}

double limitar_tasa(double actual, double objetivo, double max_tasa, double dt)
{
  const double paso = max_tasa * dt;
  return actual + std::clamp(objetivo - actual, -paso, paso);
}

}  // namespace go2
