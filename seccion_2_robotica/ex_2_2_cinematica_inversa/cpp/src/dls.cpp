// Implementación de dls.hpp.
#include "ex_2_2_cinematica_inversa/dls.hpp"

#include <algorithm>
#include <cmath>

namespace ik
{

double norma(const Vec3 & v) {return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);}

Vec3 paso_dls(const jacobianos::Mat3 & jp, const Vec3 & e, double lambda)
{
  // A = J Jᵀ + λ² I  (3×3, simétrica y definida positiva si λ > 0)
  mjtNum jt[9], a[9];
  mju_transpose(jt, jp.data(), 3, 3);
  mju_mulMatMat(a, jp.data(), jt, 3, 3, 3);
  for (int i = 0; i < 3; ++i) {a[4 * i] += lambda * lambda;}

  // y = A⁻¹ e con la factorización de Cholesky de MuJoCo (A = L Lᵀ).
  // mju_cholFactor devuelve el rango: si A es singular (λ = 0 en una
  // singularidad), se usa una regularización mínima para no dividir por cero.
  mjtNum y[3] = {e[0], e[1], e[2]};
  if (mju_cholFactor(a, 3, 1e-12) < 3) {
    for (int i = 0; i < 3; ++i) {a[4 * i] += 1e-12;}
  }
  mju_cholSolve(y, a, y, 3);

  // Δq = Jᵀ y
  Vec3 dq;
  mju_mulMatVec(dq.data(), jt, y, 3, 3);
  return dq;
}

Vec3 resolver(const mjModel * m, mjData * d, Vec3 q, const Vec3 & objetivo, const OpcionesDls & op)
{
  for (int it = 0; it < op.iteraciones; ++it) {
    const jacobianos::Jacobiano j = jacobianos::jacobiano_mujoco(m, d, q);
    const Vec3 p = jacobianos::posicion_efector(m, d, q);
    const Vec3 e = {objetivo[0] - p[0], objetivo[1] - p[1], objetivo[2] - p[2]};
    Vec3 dq = paso_dls(j.traslacion, e, op.lambda);
    // Limitar el paso: evita saltos grandes si el objetivo está lejos.
    const double mayor = std::max({std::abs(dq[0]), std::abs(dq[1]), std::abs(dq[2])});
    const double escala = mayor > op.paso_maximo ? op.paso_maximo / mayor : 1.0;
    for (int k = 0; k < 3; ++k) {
      q[k] = std::clamp(q[k] + escala * dq[k], m->jnt_range[2 * k], m->jnt_range[2 * k + 1]);
    }
  }
  return q;
}

Vec3 punto_circulo(const Vec3 & centro, double radio, double periodo, double t)
{
  const double a = 2.0 * M_PI * t / periodo;
  return {centro[0] + radio * std::cos(a), centro[1], centro[2] + radio * std::sin(a)};
}

}  // namespace ik
