// =============================================================================
// simulacion.hpp — el bucle completo: simular, medir con ruido, filtrar, controlar.
// =============================================================================
#pragma once

#include <string>

#include "ex_1_3_actuadores_sensores/control.hpp"

namespace sensores
{

struct Opciones
{
  Actuador actuador = Actuador::Motor;
  double duracion = 10.0;      // s simulados
  unsigned semilla = 1;        // ruido reproducible
  double tau_complementario = 0.1;   // s (óptimo para este ruido y sesgo)
  double tau_velocidad = 0.02;       // s (óptimo: menos = ruido, más = retraso)
  std::string csv;             // si no está vacío, guarda las señales en este fichero
};

// Errores RMS (frente al valor real de MuJoCo) de cada estimación.
struct Resultados
{
  double seguimiento = 0.0;        // θ real − θ_ref                 (rad)
  double encoder = 0.0;            // encoder cuantizado              (rad)
  double acelerometro = 0.0;       // atan2(−ax, az) con ruido        (rad)
  double giroscopio = 0.0;         // integral del giróscopo          (rad)
  double complementario = 0.0;     // fusión giróscopo + acelerómetro (rad)
  double vel_derivada = 0.0;       // diferencias del encoder          (rad/s)
  double vel_filtrada = 0.0;       // ídem + paso bajo                 (rad/s)
  double tacometro = 0.0;          // tacómetro con ruido              (rad/s)
};

// Ruta a share/ex_1_3_actuadores_sensores/models/servo_imu.xml.
std::string ruta_modelo();

Resultados simular(const Opciones & op);

}  // namespace sensores
