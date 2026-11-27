// Tests: los tres jacobianos coinciden, J·q̇ = velocidad del site y singularidad.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_2_1_jacobianos/jacobianos.hpp"

using namespace jacobianos;

class Jacobianos : public ::testing::Test
{
protected:
  hola_mujoco::ModelPtr m = hola_mujoco::cargar_modelo(ruta_modelo());
  hola_mujoco::DataPtr d{mj_makeData(m.get())};
};

TEST_F(Jacobianos, GeometriaLeidaDelModelo)
{
  const Geometria g = leer_geometria(m.get());
  EXPECT_DOUBLE_EQ(g.h, 0.4);
  EXPECT_DOUBLE_EQ(g.l2, 0.4);
  EXPECT_DOUBLE_EQ(g.l3, 0.35);
}

TEST_F(Jacobianos, CinematicaDirectaBrazoEstirado)
{
  const Vec3 p = posicion_efector(m.get(), d.get(), {0.0, 0.0, 0.0});
  EXPECT_NEAR(p[0], 0.75, 1e-12);
  EXPECT_NEAR(p[2], 0.4, 1e-12);
}

TEST_F(Jacobianos, LosTresCoincidenEnConfiguracionesAleatorias)
{
  const Geometria g = leer_geometria(m.get());
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-1.5, 1.5);
  for (int i = 0; i < 200; ++i) {
    const Vec3 q = {u(rng), u(rng), u(rng)};
    const Jacobiano jm = jacobiano_mujoco(m.get(), d.get(), q);
    const Jacobiano jn = jacobiano_numerico(m.get(), d.get(), q);
    const Jacobiano ja = jacobiano_analitico(g, q);
    EXPECT_LT(diferencia_maxima(jm.traslacion, jn.traslacion), 1e-6);
    EXPECT_LT(diferencia_maxima(jm.rotacion, jn.rotacion), 1e-6);
    EXPECT_LT(diferencia_maxima(jm.traslacion, ja.traslacion), 1e-12);
    EXPECT_LT(diferencia_maxima(jm.rotacion, ja.rotacion), 1e-12);
  }
}

TEST_F(Jacobianos, JacobianoPorVelocidadArticularEsLaVelocidadDelSite)
{
  // mj_objectVelocity da [ω; v] del site en el marco del mundo (flg_local = 0).
  const Vec3 q = {0.4, -0.2, 0.9}, qd = {0.3, -0.7, 1.1};
  for (int i = 0; i < 3; ++i) {d->qpos[i] = q[i]; d->qvel[i] = qd[i];}
  mj_forward(m.get(), d.get());
  mjtNum vel[6];
  mj_objectVelocity(m.get(), d.get(), mjOBJ_SITE, mj_name2id(m.get(), mjOBJ_SITE, "efector"),
    vel, 0);
  const Jacobiano j = jacobiano_mujoco(m.get(), d.get(), q);
  for (int f = 0; f < 3; ++f) {
    double v = 0, w = 0;
    for (int k = 0; k < 3; ++k) {
      v += j.traslacion[3 * f + k] * qd[k];
      w += j.rotacion[3 * f + k] * qd[k];
    }
    EXPECT_NEAR(v, vel[3 + f], 1e-12);
    EXPECT_NEAR(w, vel[f], 1e-12);
  }
}

TEST_F(Jacobianos, SingularidadDelCodoEstirado)
{
  const double w_doblado = manipulabilidad(jacobiano_mujoco(m.get(), d.get(), {0, 0.3, 1.2}).traslacion);
  const double w_estirado = manipulabilidad(jacobiano_mujoco(m.get(), d.get(), {0, 0.3, 0.0}).traslacion);
  EXPECT_GT(w_doblado, 0.01);
  EXPECT_LT(w_estirado, 1e-12);
}
