// Tests de la ley de impedancia (sin ROS).
#include <gtest/gtest.h>

#include <stdexcept>

#include "ex_4_3_controlador_impedancia/ley_impedancia.hpp"

using impedancia::calcular_par;

TEST(Ley, MuelleYAmortiguador)
{
  const auto tau = calcular_par({100, 50}, {10, 5}, {1.0, 0.0}, {0.8, 0.2}, {0.5, -1.0});
  EXPECT_DOUBLE_EQ(tau[0], 100 * 0.2 - 10 * 0.5);   // 15
  EXPECT_DOUBLE_EQ(tau[1], 50 * -0.2 - 5 * -1.0);   // −5
}

TEST(Ley, EnLaReferenciaYQuietoNoHayPar)
{
  const auto tau = calcular_par({100}, {10}, {0.3}, {0.3}, {0.0});
  EXPECT_DOUBLE_EQ(tau[0], 0.0);
}

TEST(Ley, TamanosDistintosLanzan)
{
  EXPECT_THROW(calcular_par({1, 2}, {1}, {0, 0}, {0, 0}, {0, 0}), std::invalid_argument);
}
