// Tests: cada controlador ante el escalón, con criterios numéricos.
#include <gtest/gtest.h>

#include <cmath>

#include "ex_2_3_control_articular/control.hpp"

using namespace control;

namespace
{
const Vec2 Q0 = {0.0, 0.0}, QREF = {0.8, -0.6};
}

TEST(Control, PdSinCompensarTieneErrorEstacionarioPorLaGravedad)
{
  const Metricas r = simular_escalon(Controlador::PD, Q0, QREF);
  EXPECT_GT(r.error_final[0], 0.05);          // e = g(q)/Kp: el hombro carga con todo
  EXPECT_TRUE(std::isinf(r.establecimiento[0]));
}

TEST(Control, CompensarLaGravedadEliminaElError)
{
  const Metricas r = simular_escalon(Controlador::PDGravedad, Q0, QREF);
  EXPECT_LT(r.error_final[0], 1e-3);
  EXPECT_LT(r.error_final[1], 1e-3);
  EXPECT_LT(r.establecimiento[0], 1.0);
}

TEST(Control, ParCalculadoSigueLaDinamicaDeSegundoOrdenElegida)
{
  const Metricas r = simular_escalon(Controlador::ParCalculado, Q0, QREF);
  const double teorico = 5.83 / std::sqrt(Ganancias{}.kp);   // ζ = 1, banda del 2 %
  for (int i = 0; i < 2; ++i) {
    EXPECT_LT(r.sobreoscilacion[i], 0.5);                    // crítico: sin sobreoscilación
    EXPECT_NEAR(r.establecimiento[i], teorico, 0.02);
    EXPECT_LT(r.error_final[i], 1e-4);
  }
  // Desacoplado: las dos joints responden igual aunque el escalón sea distinto.
  EXPECT_NEAR(r.establecimiento[0], r.establecimiento[1], 0.01);
}

TEST(Control, ParCalculadoSubamortiguadoSobreoscilaComoPrediceLaTeoria)
{
  // ζ = 0.3 → sobreoscilación = exp(−πζ/√(1−ζ²)) = 37.2 %
  const Ganancias g{100.0, 2 * 0.3 * 10.0};
  const Metricas r = simular_escalon(Controlador::ParCalculado, Q0, QREF, 3.0, g);
  EXPECT_NEAR(r.sobreoscilacion[0], 37.2, 1.0);
  EXPECT_NEAR(r.sobreoscilacion[1], 37.2, 1.0);
}
