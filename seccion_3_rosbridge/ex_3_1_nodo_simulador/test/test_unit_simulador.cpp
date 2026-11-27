// Tests de la librería de simulación (sin ROS).
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "ex_3_1_nodo_simulador/simulador.hpp"

using simulador::Simulador;

TEST(Simulador, JointsYPasoFijo)
{
  Simulador s(simulador::ruta_modelo_brazo());
  ASSERT_EQ(s.nombres_joints(), (std::vector<std::string>{"hombro", "codo"}));
  for (int i = 0; i < 1000; ++i) {s.paso();}
  EXPECT_EQ(s.pasos(), 1000);
  EXPECT_NEAR(s.tiempo(), 1.0, 1e-9);
}

TEST(Simulador, MandoDeTamanoIncorrectoLanza)
{
  Simulador s(simulador::ruta_modelo_brazo());
  EXPECT_THROW(s.fijar_mando({1.0}), std::invalid_argument);
}

TEST(Simulador, DeterministaBitABit)
{
  // Mismos mandos en los mismos pasos → exactamente el mismo estado.
  auto correr = []() {
      Simulador s(simulador::ruta_modelo_brazo());
      for (int i = 0; i < 3000; ++i) {
        if (i == 500) {s.fijar_mando({0.8, -0.6});}
        if (i == 1800) {s.fijar_mando({-0.3, 0.9});}
        s.paso();
      }
      return s.posiciones();
    };
  const auto a = correr(), b = correr();
  EXPECT_EQ(a, b);   // igualdad exacta, no aproximada
}

TEST(Simulador, ElServoLlevaElBrazoAlMando)
{
  Simulador s(simulador::ruta_modelo_brazo());
  s.fijar_mando({0.5, -0.5});
  for (int i = 0; i < 3000; ++i) {s.paso();}
  const auto q = s.posiciones();
  // Servo de posición sin compensar la gravedad: llega con un pequeño error.
  EXPECT_NEAR(q[0], 0.5, 0.1);
  EXPECT_NEAR(q[1], -0.5, 0.1);
}

TEST(Simulador, PoseDelSite)
{
  Simulador s(simulador::ruta_modelo_brazo());
  double p[3], q[4];
  s.pose_site("efector", p, q);
  EXPECT_NEAR(p[0], 0.9, 1e-9);     // brazo horizontal: 0.5 + 0.4
  EXPECT_NEAR(q[0], 1.0, 1e-9);
}

TEST(Simulador, PoseDelSiteCoherenteConQposTrasCadaPaso)
{
  // Tras paso(), la pose del site debe corresponder al qpos ACTUAL.
  Simulador s(simulador::ruta_modelo_brazo());
  s.fijar_mando({0.8, -0.6});
  for (int i = 0; i < 200; ++i) {s.paso();}
  const auto q = s.posiciones();
  double p[3], quat[4];
  s.pose_site("efector", p, quat);
  // Cinemática del brazo plano (eje −Y: q positivo levanta): x = 0.5 c1 + 0.4 c12, z = 0.5 s1 + 0.4 s12
  EXPECT_NEAR(p[0], 0.5 * std::cos(q[0]) + 0.4 * std::cos(q[0] + q[1]), 1e-12);
  EXPECT_NEAR(p[2], 0.5 * std::sin(q[0]) + 0.4 * std::sin(q[0] + q[1]), 1e-12);
}
