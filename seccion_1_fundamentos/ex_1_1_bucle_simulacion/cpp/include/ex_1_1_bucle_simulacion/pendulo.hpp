// =============================================================================
// pendulo.hpp — teoría del péndulo, simulación y medida del periodo.
//
// Es la versión C++ de python/pendulo.py: mismas funciones, mismos nombres.
// Para cargar modelos se reutiliza la librería del ejemplo 0.4.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

#include "ex_0_4_hola_mujoco/simulacion.hpp"   // ModelPtr, DataPtr, cargar_modelo

namespace pendulo
{

using hola_mujoco::DataPtr;
using hola_mujoco::ModelPtr;

// Ruta a share/ex_1_1_bucle_simulacion/models/pendulo.xml.
std::string ruta_modelo();

// Parámetros físicos leídos del modelo.
struct Parametros
{
  double inercia;    // I: inercia articular respecto a la bisagra (kg·m²)
  double masa;       // m: masa del cuerpo "pendulo" (kg)
  double distancia;  // d: distancia del centro de masas a la bisagra (m)
  double gravedad;   // g: módulo de la gravedad (m/s²)
};
Parametros parametros_fisicos(const mjModel * m);

// T₀ = 2π·√(I / (m·g·d)): aproximación de ángulos pequeños.
double periodo_angulos_pequenos(const mjModel * m);

// Integral elíptica completa de primera especie K(k), por la AGM.
double integral_eliptica_k(double k);

// Periodo exacto para la amplitud theta0 (rad): T₀·2·K(sin(θ₀/2))/π.
double periodo_exacto(const mjModel * m, double theta0);

// Resultado de una simulación: un valor por paso.
struct Trayectoria
{
  std::vector<double> tiempos;
  std::vector<double> angulos;
};
// Suelta el péndulo desde theta0 (rad) en reposo y registra θ(t).
Trayectoria simular(const mjModel * m, double theta0, double duracion);

// Instantes en que x pasa de negativo a positivo (interpolados).
std::vector<double> cruces_ascendentes(const std::vector<double> & t,
                                       const std::vector<double> & x);

// Periodo medio entre cruces ascendentes. Lanza std::runtime_error si hay < 2.
double periodo_medido(const Trayectoria & tray);

}  // namespace pendulo
