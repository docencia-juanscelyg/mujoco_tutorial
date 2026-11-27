// =============================================================================
// Ejemplo 1.1 (C++) — Periodo del péndulo: simulación frente a teoría.
//
// Versión C++ de python/pendulo.py. Mide el periodo simulado para varias
// amplitudes y lo compara con la teoría exacta y con la de ángulos pequeños.
//
// Uso:
//   ros2 run ex_1_1_bucle_simulacion periodo_pendulo              # 5° 30° 90° 150°
//   ros2 run ex_1_1_bucle_simulacion periodo_pendulo 45 120       # grados a elegir
// =============================================================================
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <vector>

#include "ex_1_1_bucle_simulacion/pendulo.hpp"

int main(int argc, char ** argv)
{
  std::vector<double> grados = {5.0, 30.0, 90.0, 150.0};
  if (argc > 1) {
    grados.clear();
    for (int i = 1; i < argc; ++i) {grados.push_back(std::atof(argv[i]));}
  }

  try {
    pendulo::ModelPtr m = hola_mujoco::cargar_modelo(pendulo::ruta_modelo());
    const pendulo::Parametros p = pendulo::parametros_fisicos(m.get());
    std::printf("Modelo: I=%.4f kg·m²  m=%.3f kg  d=%.3f m  g=%.2f m/s²  dt=%g s\n",
      p.inercia, p.masa, p.distancia, p.gravedad, m->opt.timestep);
    // Cabecera literal: printf alinea por bytes y "θ₀" ocupa más de un byte en UTF-8.
    std::printf(" θ₀ (°)  medido (s)  exacto (s)  err. exacto   T₀ (s)   err. T₀\n");

    const double t0 = pendulo::periodo_angulos_pequenos(m.get());
    for (double g : grados) {
      const double theta0 = g * M_PI / 180.0;
      const double medido = pendulo::periodo_medido(pendulo::simular(m.get(), theta0, 20.0));
      const double exacto = pendulo::periodo_exacto(m.get(), theta0);
      std::printf("%7.1f %11.5f %11.5f %12.2e %8.5f %8.2f%%\n",
        g, medido, exacto, std::abs(medido - exacto) / exacto,
        t0, 100.0 * std::abs(medido - t0) / t0);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
  return 0;
}
