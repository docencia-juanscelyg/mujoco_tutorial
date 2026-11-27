// =============================================================================
// Ejemplo 2.3 — PD, PD + gravedad y par calculado ante el mismo escalón.
//
// El brazo parte de q = (0, 0) (horizontal) y debe ir a q = (0.8, −0.6) rad.
// Las tres leyes usan las mismas ganancias (Kp = 100, Kd = 20: ωn = 10 rad/s,
// ζ = 1) y se comparan sobreoscilación, tiempo de establecimiento (2 %) y
// error final de cada joint.
//
// Uso:
//   ros2 run ex_2_3_control_articular comparar_controladores
//   ros2 run ex_2_3_control_articular comparar_controladores --csv prefijo
//     (guarda prefijo_pd.csv, prefijo_pdg.csv y prefijo_pc.csv)
// =============================================================================
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

#include "ex_2_3_control_articular/control.hpp"

int main(int argc, char ** argv)
{
  std::string prefijo;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::strcmp(argv[i], "--csv") == 0) {prefijo = argv[++i];}
  }
  const control::Vec2 q0 = {0.0, 0.0}, q_ref = {0.8, -0.6};
  const control::Ganancias g;
  try {
    std::printf("Escalón q=(%.1f, %.1f) → (%.1f, %.1f) rad   Kp=%.0f Kd=%.0f (ωn=10, ζ=1)\n",
      q0[0], q0[1], q_ref[0], q_ref[1], g.kp, g.kd);
    std::printf("%-14s %18s %20s %20s\n", "controlador", "sobreosc. (%)",
      "establec. 2% (s)", "error final (rad)");
    const struct {control::Controlador c; const char * sufijo;} casos[] = {
      {control::Controlador::PD, "pd"},
      {control::Controlador::PDGravedad, "pdg"},
      {control::Controlador::ParCalculado, "pc"}};
    for (const auto & caso : casos) {
      const std::string csv = prefijo.empty() ? "" : prefijo + "_" + caso.sufijo + ".csv";
      const control::Metricas r = control::simular_escalon(caso.c, q0, q_ref, 3.0, g, csv);
      auto ts = [](double v) {
          char b[16];
          if (std::isinf(v)) {std::snprintf(b, sizeof(b), "nunca");} else {
            std::snprintf(b, sizeof(b), "%.3f", v);
          }
          return std::string(b);
        };
      std::printf("%-14s %8.2f / %-8.2f %9s / %-9s %9.5f / %-9.5f\n", control::nombre(caso.c),
        r.sobreoscilacion[0], r.sobreoscilacion[1], ts(r.establecimiento[0]).c_str(),
        ts(r.establecimiento[1]).c_str(), r.error_final[0], r.error_final[1]);
    }
    // Sistema de 2.º orden con ζ = 1: entra en la banda del 2 % en t ≈ 5.83/ωn.
    std::printf("(valores: hombro / codo; teoría con ζ=1: establecimiento = 5.83/ωn = %.3f s)\n",
      5.83 / std::sqrt(g.kp));
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
  return 0;
}
