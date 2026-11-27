// Tests de la IK DLS: convergencia, seguimiento del círculo y singularidad.
#include <gtest/gtest.h>

#include <cmath>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_2_2_cinematica_inversa/dls.hpp"

class Dls : public ::testing::Test
{
protected:
  hola_mujoco::ModelPtr m = hola_mujoco::cargar_modelo(jacobianos::ruta_modelo());
  hola_mujoco::DataPtr d{mj_makeData(m.get())};
};

TEST_F(Dls, PasoDlsSinAmortiguarEsExactoLejosDeSingularidades)
{
  // Con λ = 0 y J invertible, J·Δq = e exactamente.
  const auto j = jacobianos::jacobiano_mujoco(m.get(), d.get(), {0.3, 0.2, 1.0}).traslacion;
  const ik::Vec3 e = {0.01, -0.02, 0.005};
  const ik::Vec3 dq = ik::paso_dls(j, e, 0.0);
  for (int f = 0; f < 3; ++f) {
    EXPECT_NEAR(j[3 * f] * dq[0] + j[3 * f + 1] * dq[1] + j[3 * f + 2] * dq[2], e[f], 1e-12);
  }
}

TEST_F(Dls, ResolverAlcanzaUnPuntoAlcanzable)
{
  const ik::Vec3 objetivo = {0.4, 0.2, 0.3};
  const ik::Vec3 q = ik::resolver(m.get(), d.get(), {0.0, 0.3, 0.9}, objetivo, {0.01, 100, 0.2});
  const ik::Vec3 p = jacobianos::posicion_efector(m.get(), d.get(), q);
  EXPECT_LT(ik::norma({p[0] - objetivo[0], p[1] - objetivo[1], p[2] - objetivo[2]}), 1e-4);
}

TEST_F(Dls, SigueElCirculoConErrorMenorQue5mm)
{
  const ik::Vec3 centro = {0.45, 0.0, 0.35};
  ik::Vec3 q = ik::resolver(m.get(), d.get(), {0.0, 0.3, 0.9},
      ik::punto_circulo(centro, 0.1, 4.0, 0.0), {0.05, 50, 0.2});
  double peor = 0.0;
  for (int k = 1; k <= 800; ++k) {
    const ik::Vec3 o = ik::punto_circulo(centro, 0.1, 4.0, 0.01 * k);
    q = ik::resolver(m.get(), d.get(), q, o);
    const ik::Vec3 p = jacobianos::posicion_efector(m.get(), d.get(), q);
    peor = std::max(peor, ik::norma({p[0] - o[0], p[1] - o[1], p[2] - o[2]}));
  }
  EXPECT_LT(peor, 0.005);
}

TEST_F(Dls, AmortiguamientoLimitaElPasoCercaDeLaSingularidad)
{
  const ik::Vec3 q = {0.0, 0.0, 0.01};
  const auto j = jacobianos::jacobiano_mujoco(m.get(), d.get(), q).traslacion;
  const auto p = jacobianos::posicion_efector(m.get(), d.get(), q);
  const ik::Vec3 e = {0.80 - p[0], -p[1], 0.4 - p[2]};
  const double sin_amortiguar = ik::norma(ik::paso_dls(j, e, 0.0));
  const double amortiguado = ik::norma(ik::paso_dls(j, e, 0.05));
  EXPECT_GT(sin_amortiguar, 10.0 * amortiguado);
  EXPECT_LT(amortiguado, 1.0);
}
