// Ejemplo 6.1 — Cinemática directa e inversa analítica de una pata del Go2.
#include "ex_6_1_go2_trote/pata_ik.hpp"

#include <algorithm>
#include <cmath>

namespace go2
{

int lado(int pata) {return (pata == FL || pata == RL) ? 1 : -1;}
int frente(int pata) {return (pata == FR || pata == FL) ? 1 : -1;}

Vec3 posicion_cadera(int pata, const GeometriaPata & g)
{
  return {frente(pata) * g.x_cadera, lado(pata) * g.y_cadera, 0.0};
}

Vec3 fk_pata(int pata, const Vec3 & q, const GeometriaPata & g)
{
  // De dentro afuera: rodilla → pie, girado por la rodilla; + muslo, girado por la
  // cadera; + desplazamiento lateral, girado por la abducción.
  // Ry(θ)·(x, y, z) = (x cosθ + z sinθ, y, −x sinθ + z cosθ)
  const double c3 = std::cos(q[2]), s3 = std::sin(q[2]);
  const double px = -g.l_pierna_x * c3 - g.l_pierna_z * s3;
  const double pz = g.l_pierna_x * s3 - g.l_pierna_z * c3 - g.l_muslo;
  const double c2 = std::cos(q[1]), s2 = std::sin(q[1]);
  const double x = px * c2 + pz * s2;
  const double z = -px * s2 + pz * c2;
  const double y = lado(pata) * g.d_muslo;
  // Rx(θ)·(x, y, z) = (x, y cosθ − z sinθ, y sinθ + z cosθ)
  const double c1 = std::cos(q[0]), s1 = std::sin(q[0]);
  const Vec3 cadera = posicion_cadera(pata, g);
  return {cadera[0] + x, cadera[1] + y * c1 - z * s1, cadera[2] + y * s1 + z * c1};
}

Vec3 ik_pata(int pata, const Vec3 & pie, const GeometriaPata & g)
{
  const Vec3 cadera = posicion_cadera(pata, g);
  const double vx = pie[0] - cadera[0], vy = pie[1] - cadera[1], vz = pie[2] - cadera[2];

  // 1. Abducción. Tras deshacer Rx(q1), el pie debe quedar a y' = ±d:
  //    y' = cos(q1)·vy + sin(q1)·vz = r·cos(q1 − α) = d,  con (vy, vz) = r(cos α, sin α).
  //    Dos soluciones q1 = α ± acos(d/r); vale la que deja el pie por debajo (z' < 0).
  const double d = lado(pata) * g.d_muslo;
  const double r = std::hypot(vy, vz);
  const double alfa = std::atan2(vz, vy);
  const double beta = std::acos(std::clamp(d / r, -1.0, 1.0));
  double q1 = 0.0, zp = 0.0;
  bool hay = false;
  for (const double signo : {1.0, -1.0}) {
    const double candidato = std::remainder(alfa + signo * beta, 2.0 * M_PI);
    const double z = -std::sin(candidato) * vy + std::cos(candidato) * vz;
    if (z < 0.0 && (!hay || std::abs(candidato) < std::abs(q1))) {
      q1 = candidato;
      zp = z;
      hay = true;
    }
  }

  // 2. Brazo 2R en el plano sagital, con X = −x, Z = −z' (positivos hacia atrás y abajo):
  //    X = L2 sin q2 + L3 sin(q2 + q3e),  Z = L2 cos q2 + L3 cos(q2 + q3e)
  //    La pierna no es recta: L3 = |(lx, lz)| y q3 = q3e − δ, con δ = atan2(lx, lz).
  const double l2 = g.l_muslo;
  const double l3 = std::hypot(g.l_pierna_x, g.l_pierna_z);
  const double delta = std::atan2(g.l_pierna_x, g.l_pierna_z);
  const double X = -vx, Z = -zp;
  const double c = std::clamp((X * X + Z * Z - l2 * l2 - l3 * l3) / (2.0 * l2 * l3), -1.0, 1.0);
  const double q3e = -std::acos(c);                      // rodilla hacia atrás
  const double q2 = std::atan2(X, Z) - std::atan2(l3 * std::sin(q3e), l2 + l3 * std::cos(q3e));
  return {q1, q2, q3e - delta};
}

}  // namespace go2
