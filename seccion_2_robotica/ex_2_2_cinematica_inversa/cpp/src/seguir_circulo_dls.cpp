// =============================================================================
// Ejemplo 2.2 (C++) — El efector del brazo RRR sigue un círculo con DLS.
//
// A 100 Hz se calcula el punto del círculo y se resuelve la IK desde la q
// anterior (5 iteraciones DLS). Se mide el error de posición del efector.
// Después se compara λ = 0 (pseudoinversa) con λ = 0.05 cerca de una
// singularidad: objetivo fuera de alcance, con el brazo a punto de estirarse.
//
// Uso:
//   ros2 run ex_2_2_cinematica_inversa seguir_circulo_dls
//   ros2 run ex_2_2_cinematica_inversa seguir_circulo_dls --lambda 0.01
// =============================================================================
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_2_2_cinematica_inversa/dls.hpp"

int main(int argc, char ** argv)
{
  ik::OpcionesDls op;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::strcmp(argv[i], "--lambda") == 0) {op.lambda = std::stod(argv[++i]);}
  }
  try {
    auto m = hola_mujoco::cargar_modelo(jacobianos::ruta_modelo());
    hola_mujoco::DataPtr d(mj_makeData(m.get()));

    // --- Círculo de 10 cm de radio, 4 s por vuelta, delante del brazo ----------
    const ik::Vec3 centro = {0.45, 0.0, 0.35};
    const double radio = 0.10, periodo = 4.0, dt = 0.01;
    ik::Vec3 q = {0.0, 0.3, 0.9};                                // postura inicial
    q = ik::resolver(m.get(), d.get(), q, ik::punto_circulo(centro, radio, periodo, 0.0),
      {op.lambda, 50, op.paso_maximo});                         // llegar al punto de partida
    double error_max = 0.0, suma2 = 0.0;
    int n = 0;
    for (double t = dt; t <= 2 * periodo + 1e-9; t += dt) {
      const ik::Vec3 objetivo = ik::punto_circulo(centro, radio, periodo, t);
      q = ik::resolver(m.get(), d.get(), q, objetivo, op);
      const ik::Vec3 p = jacobianos::posicion_efector(m.get(), d.get(), q);
      const double e = ik::norma({p[0] - objetivo[0], p[1] - objetivo[1], p[2] - objetivo[2]});
      error_max = std::max(error_max, e);
      suma2 += e * e;
      ++n;
    }
    std::printf("Círculo r=%.2f m, periodo %.1f s, 2 vueltas a %.0f Hz, λ=%.3f\n",
      radio, periodo, 1.0 / dt, op.lambda);
    std::printf("error máximo=%.2e mm  RMS=%.2e mm\n", 1000 * error_max,
      1000 * std::sqrt(suma2 / n));

    // --- Cerca de la singularidad: objetivo a 0.80 m (alcance 0.75 m) ---------
    std::printf("\nObjetivo fuera de alcance (brazo casi estirado, q3=0.01):\n");
    const ik::Vec3 q_casi = {0.0, 0.0, 0.01};
    const jacobianos::Jacobiano j = jacobianos::jacobiano_mujoco(m.get(), d.get(), q_casi);
    const ik::Vec3 p = jacobianos::posicion_efector(m.get(), d.get(), q_casi);
    const ik::Vec3 e = {0.80 - p[0], 0.0 - p[1], 0.4 - p[2]};
    for (double lambda : {0.0, 0.01, 0.05}) {
      const ik::Vec3 dq = ik::paso_dls(j.traslacion, e, lambda);
      std::printf("  λ=%.2f  ‖Δq‖=%.3f rad\n", lambda, ik::norma(dq));
    }
  } catch (const std::exception & ex) {
    std::fprintf(stderr, "ERROR: %s\n", ex.what());
    return 1;
  }
  return 0;
}
