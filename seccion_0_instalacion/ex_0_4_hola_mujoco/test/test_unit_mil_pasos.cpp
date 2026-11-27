// =============================================================================
// Tests de física: cargar el péndulo y avanzar 1000 pasos.
//
// Muestran cómo escribir un gtest con MuJoCo:
//   - MilPasosAvanzanUnSegundo: el tiempo avanza timestep por paso.
//   - ConservaEnergiaYValoresFinitos: sin rozamiento, partiendo de 90° en
//     reposo, el péndulo nunca supera 90° (no gana energía) y la simulación
//     no produce NaN/inf.
// =============================================================================
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>

#include "ex_0_4_hola_mujoco/simulacion.hpp"

using namespace hola_mujoco;

TEST(MilPasos, MilPasosAvanzanUnSegundo)
{
  ModelPtr m = cargar_modelo(ruta_modelo("pendulo.xml"));
  DataPtr d(mj_makeData(m.get()));
  for (int i = 0; i < 1000; ++i) {mj_step(m.get(), d.get());}
  // Comparar dobles con tolerancia, nunca con ==.
  EXPECT_NEAR(d->time, 1000 * m->opt.timestep, 1e-9);
}

TEST(MilPasos, ConservaEnergiaYValoresFinitos)
{
  ModelPtr m = cargar_modelo(ruta_modelo("pendulo.xml"));
  DataPtr d(mj_makeData(m.get()));
  d->qpos[0] = M_PI / 2.0;
  for (int i = 0; i < 1000; ++i) {
    mj_step(m.get(), d.get());
    // ASSERT_* detiene el test en el primer fallo; << añade contexto al mensaje.
    ASSERT_TRUE(std::isfinite(d->qpos[0])) << "paso " << i;
    ASSERT_TRUE(std::isfinite(d->qvel[0])) << "paso " << i;
    ASSERT_LE(std::abs(d->qpos[0]), M_PI / 2.0 + 0.01) << "paso " << i;
  }
}
