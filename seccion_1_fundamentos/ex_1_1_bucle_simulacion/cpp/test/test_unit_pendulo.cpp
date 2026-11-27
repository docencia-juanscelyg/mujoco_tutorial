// Tests unitarios de la librería del péndulo (mismos criterios que la parte Python).
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "ex_1_1_bucle_simulacion/pendulo.hpp"

namespace
{

pendulo::ModelPtr cargar() {return hola_mujoco::cargar_modelo(pendulo::ruta_modelo());}

}  // namespace

TEST(Pendulo, ParametrosFisicos)
{
  auto m = cargar();
  const auto p = pendulo::parametros_fisicos(m.get());
  EXPECT_NEAR(p.inercia, 1.0 + 0.4 * 0.05 * 0.05, 1e-9);   // m·L² + (2/5)·m·r²
  EXPECT_NEAR(p.masa, 1.0, 1e-12);
  EXPECT_NEAR(p.distancia, 1.0, 1e-12);
  EXPECT_NEAR(p.gravedad, 9.81, 1e-12);
}

TEST(Pendulo, IntegralEliptica)
{
  EXPECT_NEAR(pendulo::integral_eliptica_k(0.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(pendulo::integral_eliptica_k(std::sin(M_PI / 4.0)), 1.854075, 1e-6);
}

TEST(Pendulo, CrucesInterpolados)
{
  std::vector<double> t, x;
  for (int i = 0; i <= 2000; ++i) {
    t.push_back(i * 0.001);
    x.push_back(std::sin(2.0 * M_PI * (t.back() - 0.1)));
  }
  const auto c = pendulo::cruces_ascendentes(t, x);
  ASSERT_EQ(c.size(), 2u);
  EXPECT_NEAR(c[0], 0.1, 1e-6);
  EXPECT_NEAR(c[1], 1.1, 1e-6);
}

TEST(Pendulo, PeriodoMedidoIgualATeoriaExacta)
{
  auto m = cargar();
  for (double grados : {5.0, 30.0, 90.0, 150.0}) {
    const double theta0 = grados * M_PI / 180.0;
    const double medido = pendulo::periodo_medido(pendulo::simular(m.get(), theta0, 10.0));
    const double exacto = pendulo::periodo_exacto(m.get(), theta0);
    EXPECT_LT(std::abs(medido - exacto) / exacto, 1e-6) << "θ₀ = " << grados << "°";
  }
}

TEST(Pendulo, SimulacionCortaLanzaExcepcion)
{
  auto m = cargar();
  EXPECT_THROW(pendulo::periodo_medido(pendulo::simular(m.get(), 0.5, 0.5)), std::runtime_error);
}
