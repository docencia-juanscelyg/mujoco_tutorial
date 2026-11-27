// Implementación de jacobianos.hpp.
#include "ex_2_1_jacobianos/jacobianos.hpp"

#include <ament_index_cpp/get_package_share_path.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace jacobianos
{

namespace
{

int id_efector(const mjModel * m)
{
  const int id = mj_name2id(m, mjOBJ_SITE, "efector");
  if (id < 0) {throw std::runtime_error("el modelo no tiene el site 'efector'");}
  return id;
}

// Fija qpos y calcula la cinemática (posiciones y orientaciones globales).
void fijar_q(const mjModel * m, mjData * d, const Vec3 & q)
{
  for (int i = 0; i < 3; ++i) {d->qpos[i] = q[i];}
  mj_kinematics(m, d);
}

}  // namespace

std::string ruta_modelo()
{
  return (ament_index_cpp::get_package_share_path("ex_2_1_jacobianos") / "models" /
         "brazo_3r.xml").string();
}

Geometria leer_geometria(const mjModel * m)
{
  // body_pos: posición de cada cuerpo en el marco de su padre (3 valores por cuerpo).
  auto pos = [m](const char * cuerpo) {
      const int id = mj_name2id(m, mjOBJ_BODY, cuerpo);
      if (id < 0) {throw std::runtime_error(std::string("falta el cuerpo ") + cuerpo);}
      return m->body_pos + 3 * id;
    };
  const int s = id_efector(m);
  return {pos("base")[2] + pos("brazo")[2], pos("antebrazo")[0], m->site_pos[3 * s]};
}

Vec3 posicion_efector(const mjModel * m, mjData * d, const Vec3 & q)
{
  fijar_q(m, d, q);
  const mjtNum * p = d->site_xpos + 3 * id_efector(m);
  return {p[0], p[1], p[2]};
}

Jacobiano jacobiano_mujoco(const mjModel * m, mjData * d, const Vec3 & q)
{
  fijar_q(m, d, q);
  // mj_jacSite usa los ejes y anclajes de las joints (mj_kinematics) y los
  // centros de masas de los subárboles (mj_comPos).
  mj_comPos(m, d);
  Jacobiano j;
  mj_jacSite(m, d, j.traslacion.data(), j.rotacion.data(), id_efector(m));
  return j;
}

Jacobiano jacobiano_numerico(const mjModel * m, mjData * d, const Vec3 & q, double eps)
{
  const int s = id_efector(m);
  Jacobiano j;
  for (int k = 0; k < 3; ++k) {
    Vec3 qa = q, qb = q;
    qa[k] += eps;
    qb[k] -= eps;

    // Traslación: (p(q + eps) − p(q − eps)) / 2eps, columna k.
    fijar_q(m, d, qa);
    mjtNum pa[3], ra[9];
    mju_copy3(pa, d->site_xpos + 3 * s);
    mju_copy(ra, d->site_xmat + 9 * s, 9);
    fijar_q(m, d, qb);
    mjtNum pb[3], rb[9];
    mju_copy3(pb, d->site_xpos + 3 * s);
    mju_copy(rb, d->site_xmat + 9 * s, 9);
    for (int f = 0; f < 3; ++f) {j.traslacion[3 * f + k] = (pa[f] - pb[f]) / (2 * eps);}

    // Rotación: Ṙ·Rᵀ = [ω]× (matriz antisimétrica). Con Ṙ ≈ (Ra − Rb)/2eps y R en q,
    // se extraen las componentes de ω en el marco del MUNDO.
    fijar_q(m, d, q);
    const mjtNum * r = d->site_xmat + 9 * s;
    mjtNum dr[9], w[9], rt[9];
    for (int i = 0; i < 9; ++i) {dr[i] = (ra[i] - rb[i]) / (2 * eps);}
    mju_transpose(rt, r, 3, 3);
    mju_mulMatMat(w, dr, rt, 3, 3, 3);      // w = Ṙ·Rᵀ
    j.rotacion[0 * 3 + k] = w[7];           // ωx = w(2,1)
    j.rotacion[1 * 3 + k] = w[2];           // ωy = w(0,2)
    j.rotacion[2 * 3 + k] = w[3];           // ωz = w(1,0)
  }
  return j;
}

Jacobiano jacobiano_analitico(const Geometria & g, const Vec3 & q)
{
  // Cinemática directa del RRR (giro de +q alrededor de +Y lleva X a (cos q, 0, −sin q)):
  //   r = L2·cos q2 + L3·cos(q2+q3)            alcance horizontal
  //   x = r·cos q1,  y = r·sin q1,  z = h − L2·sin q2 − L3·sin(q2+q3)
  const double c1 = std::cos(q[0]), s1 = std::sin(q[0]);
  const double c2 = std::cos(q[1]), s2 = std::sin(q[1]);
  const double c23 = std::cos(q[1] + q[2]), s23 = std::sin(q[1] + q[2]);
  const double r = g.l2 * c2 + g.l3 * c23;
  const double dr2 = -g.l2 * s2 - g.l3 * s23, dr3 = -g.l3 * s23;
  const double dz2 = -g.l2 * c2 - g.l3 * c23, dz3 = -g.l3 * c23;

  Jacobiano j;
  j.traslacion = {-r * s1, dr2 * c1, dr3 * c1,
    r * c1, dr2 * s1, dr3 * s1,
    0.0, dz2, dz3};
  // Rotación: q1 gira alrededor de Z del mundo; q2 y q3, alrededor del eje Y
  // girado por q1, que en el mundo es (−sin q1, cos q1, 0).
  j.rotacion = {0.0, -s1, -s1,
    0.0, c1, c1,
    1.0, 0.0, 0.0};
  return j;
}

double diferencia_maxima(const Mat3 & a, const Mat3 & b)
{
  double maxima = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {maxima = std::max(maxima, std::abs(a[i] - b[i]));}
  return maxima;
}

double manipulabilidad(const Mat3 & j)
{
  const double det = j[0] * (j[4] * j[8] - j[5] * j[7]) - j[1] * (j[3] * j[8] - j[5] * j[6]) +
    j[2] * (j[3] * j[7] - j[4] * j[6]);
  return std::abs(det);
}

}  // namespace jacobianos
