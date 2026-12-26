// =============================================================================
// Ejemplo 0.4 — "Hola MuJoCo" en C++
//
// El programa C++ más pequeño con MuJoCo, en cuatro pasos:
//   0. Comprobar versiones: cabeceras == librería == versions.yaml.
//   1. Cargar un modelo MJCF (mjModel) con mj_loadXML.
//   2. Crear el estado de simulación (mjData) a partir del modelo.
//   3. Avanzar la física con mj_step en un bucle de paso fijo.
//
// No usa ROS en ejecución: ros2 run solo sirve para encontrar el binario.
//
// Uso:
//   ros2 run ex_0_4_hola_mujoco hola_mujoco            # péndulo incluido
//   ros2 run ex_0_4_hola_mujoco hola_mujoco otro.xml   # cualquier MJCF
// =============================================================================
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <exception>
#include <string>

#include "ex_0_4_hola_mujoco/simulacion.hpp"

int main(int argc, char ** argv)
{
  using namespace hola_mujoco;

  // --- 0. Versiones ----------------------------------------------------------
  // Tres números que deben coincidir. Si cabeceras y librería difieren, el
  // binario se compiló contra un MuJoCo y se ejecuta con otro (ver docs/FAQ.md).
  std::printf("MuJoCo cabeceras : %s\n", version_mujoco_cabeceras().c_str());
  std::printf("MuJoCo librería  : %s\n", version_mujoco_runtime().c_str());
  std::printf("versions.yaml    : %s\n", TUTORIAL_MUJOCO_C_VERSION);
  if (mjVERSION_HEADER != mj_version()) {
    std::fprintf(stderr, "ERROR: cabeceras y librería de MuJoCo no coinciden.\n");
    return 1;
  }

  try {
    // --- 1. Cargar el modelo ---------------------------------------------------
    const std::string ruta = argc > 1 ? argv[1] : ruta_modelo("pendulo.xml");
    ModelPtr m = cargar_modelo(ruta);
    // nq = nº de coordenadas de posición, nv = nº de velocidades (grados de
    // libertad), nu = nº de actuadores. Desde MuJoCo 3.12 son mjtSize (int64):
    // se imprimen con %lld tras convertirlos a long long.
    std::printf("Modelo '%s': nq=%lld nv=%lld nu=%lld, timestep=%.4f s\n",
      ruta.c_str(), static_cast<long long>(m->nq), static_cast<long long>(m->nv),
      static_cast<long long>(m->nu), m->opt.timestep);

    // --- 2. Estado de simulación ---------------------------------------------
    // mjModel es constante (geometría, masas, opciones...).
    // mjData cambia en cada paso (qpos, qvel, fuerzas, tiempo...).
    DataPtr d(mj_makeData(m.get()));

    // Condición inicial: péndulo horizontal (90°) y en reposo.
    if (m->nq > 0) {d->qpos[0] = M_PI / 2.0;}

    // --- 3. Bucle de simulación ----------------------------------------------
    // Paso fijo: cada mj_step avanza exactamente m->opt.timestep segundos
    // (0.001 s en pendulo.xml), así que 1000 pasos = 1 s de tiempo simulado.
    const int pasos = 1000;
    for (int i = 0; i < pasos; ++i) {
      mj_step(m.get(), d.get());
      if (i % 200 == 0 && m->nq > 0) {
        std::printf("  t=%.3f s  qpos[0]=%+.4f rad\n", d->time, d->qpos[0]);
      }
    }
    std::printf("Hola MuJoCo: %d pasos, t_final=%.3f s\n", pasos, d->time);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
  return 0;   // m y d se liberan aquí solos (unique_ptr)
}
