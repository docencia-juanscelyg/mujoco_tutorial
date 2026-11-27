// =============================================================================
// ley_impedancia.hpp — la ley de control, sin ROS (se prueba con gtest).
//
//     τᵢ = Kᵢ·(q_refᵢ − qᵢ) − Dᵢ·q̇ᵢ
//
// Cada joint se comporta como un muelle (rigidez K, N·m/rad) con un
// amortiguador (D, N·m·s/rad) entre su posición y la referencia. Ante una
// fuerza externa (o la gravedad) la joint cede: en equilibrio K·Δq = τ_externo.
// =============================================================================
#pragma once

#include <stdexcept>
#include <vector>

namespace impedancia
{

inline std::vector<double> calcular_par(
  const std::vector<double> & rigidez, const std::vector<double> & amortiguamiento,
  const std::vector<double> & q_ref, const std::vector<double> & q, const std::vector<double> & qd)
{
  const size_t n = q.size();
  if (rigidez.size() != n || amortiguamiento.size() != n || q_ref.size() != n || qd.size() != n) {
    throw std::invalid_argument("calcular_par: tamaños distintos");
  }
  std::vector<double> tau(n);
  for (size_t i = 0; i < n; ++i) {
    tau[i] = rigidez[i] * (q_ref[i] - q[i]) - amortiguamiento[i] * qd[i];
  }
  return tau;
}

}  // namespace impedancia
