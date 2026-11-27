// Tests de los filtros con señales sintéticas (sin MuJoCo).
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <random>
#include <vector>

#include "ex_1_3_actuadores_sensores/filtros.hpp"

using namespace sensores;

TEST(Filtros, CuantizarErrorMenorQueMediaCuenta)
{
  const int cuentas = 1024;
  const double media_cuenta = M_PI / cuentas;
  for (double a = -3.0; a < 3.0; a += 0.0137) {
    EXPECT_LE(std::abs(cuantizar(a, cuentas) - a), media_cuenta + 1e-15);
  }
  EXPECT_DOUBLE_EQ(cuantizar(0.0, cuentas), 0.0);
}

TEST(Filtros, InclinacionAcelerometro)
{
  const double g = 9.81;
  for (double th : {-1.0, 0.0, 0.3, 1.2}) {
    // Medida ideal del acelerómetro inclinado th alrededor de Y.
    EXPECT_NEAR(inclinacion_acelerometro(-g * std::sin(th), g * std::cos(th)), th, 1e-12);
  }
}

TEST(Filtros, PasoBajoConvergeAlEscalon)
{
  FiltroPasoBajo f(0.1);
  f.actualizar(0.0, 0.001);                                 // inicializa en 0
  for (int i = 0; i < 1000; ++i) {f.actualizar(1.0, 0.001);}   // 1 s = 10 τ
  EXPECT_NEAR(f.valor(), 1.0, 1e-4);
}

TEST(Filtros, ComplementarioEliminaDerivaDelGiroscopio)
{
  // Ángulo real constante 0.5 rad; giroscopio con sesgo de 0.05 rad/s.
  FiltroComplementario f(0.5);
  double integral = 0.5;
  for (int i = 0; i < 20000; ++i) {     // 20 s
    f.actualizar(0.05, 0.5, 0.001);
    integral += 0.05 * 0.001;
  }
  EXPECT_NEAR(integral, 1.5, 1e-9);     // la integral pura deriva 1 rad
  // El filtro se queda cerca: error estacionario = sesgo·τ = 0.025 rad.
  EXPECT_NEAR(f.valor(), 0.5 + 0.05 * 0.5, 1e-3);
}

TEST(Filtros, RmsError)
{
  EXPECT_DOUBLE_EQ(rms_error({1.0, 2.0}, {1.0, 2.0}), 0.0);
  EXPECT_DOUBLE_EQ(rms_error({1.0, -1.0}, {0.0, 0.0}), 1.0);
  EXPECT_THROW(rms_error({1.0}, {}), std::invalid_argument);
}
