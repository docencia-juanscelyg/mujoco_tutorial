// =============================================================================
// Ejemplo 2.1 — Jacobiano de MuJoCo frente al numérico y al analítico.
//
// Para N configuraciones aleatorias del brazo RRR calcula los tres jacobianos
// y muestra la mayor diferencia. Después enseña uno completo y la
// manipulabilidad del brazo al acercarse a una singularidad (codo estirado).
//
// Uso:
//   ros2 run ex_2_1_jacobianos comparar_jacobianos          # 1000 configuraciones
//   ros2 run ex_2_1_jacobianos comparar_jacobianos 200
// =============================================================================
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <random>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_2_1_jacobianos/jacobianos.hpp"

using namespace jacobianos;

namespace
{

void imprimir(const char * titulo, const Mat3 & j)
{
  std::printf("%s\n", titulo);
  for (int f = 0; f < 3; ++f) {
    std::printf("   [%+9.5f %+9.5f %+9.5f]\n", j[3 * f], j[3 * f + 1], j[3 * f + 2]);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  const int n = argc > 1 ? std::atoi(argv[1]) : 1000;
  try {
    auto m = hola_mujoco::cargar_modelo(ruta_modelo());
    hola_mujoco::DataPtr d(mj_makeData(m.get()));
    const Geometria g = leer_geometria(m.get());
    std::printf("Brazo RRR: h=%.2f m  L2=%.2f m  L3=%.2f m\n", g.h, g.l2, g.l3);

    // Configuraciones aleatorias dentro de los límites de cada joint (jnt_range).
    std::mt19937 rng(42);
    double err_num_p = 0, err_num_r = 0, err_ana_p = 0, err_ana_r = 0;
    for (int i = 0; i < n; ++i) {
      Vec3 q;
      for (int k = 0; k < 3; ++k) {
        std::uniform_real_distribution<double> u(m->jnt_range[2 * k], m->jnt_range[2 * k + 1]);
        q[k] = u(rng);
      }
      const Jacobiano jm = jacobiano_mujoco(m.get(), d.get(), q);
      const Jacobiano jn = jacobiano_numerico(m.get(), d.get(), q);
      const Jacobiano ja = jacobiano_analitico(g, q);
      err_num_p = std::max(err_num_p, diferencia_maxima(jm.traslacion, jn.traslacion));
      err_num_r = std::max(err_num_r, diferencia_maxima(jm.rotacion, jn.rotacion));
      err_ana_p = std::max(err_ana_p, diferencia_maxima(jm.traslacion, ja.traslacion));
      err_ana_r = std::max(err_ana_r, diferencia_maxima(jm.rotacion, ja.rotacion));
    }
    std::printf("%d configuraciones aleatorias:\n", n);
    std::printf("  MuJoCo vs numérico   traslación=%.2e  rotación=%.2e\n", err_num_p, err_num_r);
    std::printf("  MuJoCo vs analítico  traslación=%.2e  rotación=%.2e\n", err_ana_p, err_ana_r);

    const Vec3 q_ejemplo = {0.5, -0.3, 0.8};
    const Jacobiano j = jacobiano_mujoco(m.get(), d.get(), q_ejemplo);
    std::printf("\nq = (%.1f, %.1f, %.1f) rad\n", q_ejemplo[0], q_ejemplo[1], q_ejemplo[2]);
    imprimir("Jp (traslación) =", j.traslacion);
    imprimir("Jr (rotación) =", j.rotacion);

    std::printf("\nManipulabilidad al estirar el codo (q = (0, 0.3, q3)):\n");
    for (double q3 : {1.2, 0.6, 0.2, 0.05, 0.0}) {
      const double w = manipulabilidad(jacobiano_mujoco(m.get(), d.get(), {0.0, 0.3, q3}).traslacion);
      std::printf("  q3=%.2f  w=%.5f\n", q3, w);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
  return 0;
}
