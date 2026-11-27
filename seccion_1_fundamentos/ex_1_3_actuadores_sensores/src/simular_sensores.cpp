// =============================================================================
// Ejemplo 1.3 — Actuadores y sensores con ruido.
//
// Mueve el eslabón siguiendo una senoide con el actuador elegido, mide con
// sensores imperfectos (encoder cuantizado, IMU con ruido y sesgo), estima
// ángulo y velocidad con filtros, e imprime el error RMS de cada estimación.
//
// Uso:
//   ros2 run ex_1_3_actuadores_sensores simular_sensores
//   ros2 run ex_1_3_actuadores_sensores simular_sensores --actuador posicion
//   ros2 run ex_1_3_actuadores_sensores simular_sensores --csv senales.csv --duracion 5
// Opciones: --actuador motor|posicion|velocidad   --duracion S   --semilla N   --csv FICHERO
//           --tau-comp S (filtro complementario)   --tau-vel S (paso bajo de velocidad)
// =============================================================================
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <string>

#include "ex_1_3_actuadores_sensores/simulacion.hpp"

int main(int argc, char ** argv)
{
  sensores::Opciones op;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      auto siguiente = [&]() -> std::string {
          if (i + 1 >= argc) {throw std::invalid_argument("falta el valor de " + arg);}
          return argv[++i];
        };
      if (arg == "--actuador") {
        op.actuador = sensores::actuador_desde_texto(siguiente());
      } else if (arg == "--duracion") {
        op.duracion = std::stod(siguiente());
      } else if (arg == "--semilla") {
        op.semilla = static_cast<unsigned>(std::stoul(siguiente()));
      } else if (arg == "--tau-comp") {
        op.tau_complementario = std::stod(siguiente());
      } else if (arg == "--tau-vel") {
        op.tau_velocidad = std::stod(siguiente());
      } else if (arg == "--csv") {
        op.csv = siguiente();
      } else if (arg.rfind("--ros-args", 0) == 0) {
        break;                     // argumentos que añade ros2 launch
      } else {
        throw std::invalid_argument("opción desconocida: " + arg);
      }
    }

    const sensores::Resultados r = sensores::simular(op);
    std::printf("actuador=%s  duración=%.1f s  semilla=%u  tau_comp=%g s  tau_vel=%g s\n",
      sensores::nombre(op.actuador), op.duracion, op.semilla, op.tau_complementario,
      op.tau_velocidad);
    std::printf("seguimiento      RMS=%.4f rad\n", r.seguimiento);
    std::printf("-- ángulo (rad) --\n");
    std::printf("encoder          RMS=%.5f\n", r.encoder);
    std::printf("acelerometro     RMS=%.5f\n", r.acelerometro);
    std::printf("giroscopio       RMS=%.5f\n", r.giroscopio);
    std::printf("complementario   RMS=%.5f\n", r.complementario);
    std::printf("-- velocidad (rad/s) --\n");
    std::printf("vel_derivada     RMS=%.5f\n", r.vel_derivada);
    std::printf("vel_filtrada     RMS=%.5f\n", r.vel_filtrada);
    std::printf("tacometro        RMS=%.5f\n", r.tacometro);
    if (!op.csv.empty()) {std::printf("señales guardadas en %s\n", op.csv.c_str());}
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
  return 0;
}
