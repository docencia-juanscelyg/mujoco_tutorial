// =============================================================================
// dls.hpp — cinemática inversa por mínimos cuadrados amortiguados (DLS).
//
// Queremos q tal que p(q) = p*. Partiendo de la q actual, cada iteración
// resuelve el paso que mejor reduce el error e = p* − p(q):
//
//     Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e          (Levenberg-Marquardt / DLS)
//
// Con λ = 0 es la pseudoinversa de Moore-Penrose: exacta lejos de las
// singularidades, pero Δq se dispara cerca de ellas. λ > 0 limita el paso a
// cambio de un pequeño error residual.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include "ex_2_1_jacobianos/jacobianos.hpp"

namespace ik
{

using jacobianos::Vec3;

struct OpcionesDls
{
  double lambda = 0.05;       // amortiguamiento (m)
  int iteraciones = 5;        // iteraciones por llamada
  double paso_maximo = 0.2;   // rad: límite de ‖Δq‖∞ por iteración
};

// Un paso DLS: devuelve Δq para reducir el error e con el jacobiano Jp (3×3).
Vec3 paso_dls(const jacobianos::Mat3 & jp, const Vec3 & e, double lambda);

// Itera DLS desde q hacia el objetivo y devuelve la q final (dentro de jnt_range).
Vec3 resolver(const mjModel * m, mjData * d, Vec3 q, const Vec3 & objetivo,
              const OpcionesDls & op = {});

// Objetivo en un círculo de radio r en el plano vertical XZ, centrado en c,
// recorrido una vez cada `periodo` segundos.
Vec3 punto_circulo(const Vec3 & centro, double radio, double periodo, double t);

double norma(const Vec3 & v);

}  // namespace ik
