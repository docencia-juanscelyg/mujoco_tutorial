// Tests de la geometría del pick & place (sin ROS).
#include <gtest/gtest.h>

#include <cmath>

#include "ex_5_1_moveit_pick_place/plan_agarre.hpp"

using ex_5_1::Punto;

// Aplica el cuaternión (x, y, z, w) a un vector: v' = q v q*.
static Punto rotar(const std::array<double, 4> & q, const Punto & v)
{
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double r[3][3] = {
    {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
    {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
    {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
  return {r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
    r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
    r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z};
}

TEST(PlanAgarre, ManoApuntaHaciaAbajoConCualquierYaw)
{
  for (double yaw : {0.0, 0.5, -1.2, M_PI}) {
    const auto q = ex_5_1::orientacion_hacia_abajo(yaw);
    EXPECT_NEAR(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1.0, 1e-12);
    const Punto z = rotar(q, {0, 0, 1});             // eje Z de la mano en el mundo
    EXPECT_NEAR(z.x, 0.0, 1e-12);
    EXPECT_NEAR(z.y, 0.0, 1e-12);
    EXPECT_NEAR(z.z, -1.0, 1e-12);
    const Punto x = rotar(q, {1, 0, 0});             // el yaw gira el eje X de la mano
    EXPECT_NEAR(std::atan2(x.y, x.x), std::remainder(yaw, 2 * M_PI), 1e-9);
  }
}

TEST(PlanAgarre, ElTcpQuedaDondeSePide)
{
  const Punto tcp{0.5, -0.2, 0.22};
  const auto mano = ex_5_1::mano_para_tcp(tcp, 0.3);
  // TCP = origen de la mano + kTcpDesdeMano · (eje Z de la mano)
  const Punto z = rotar(mano.cuaternion, {0, 0, 1});
  EXPECT_NEAR(mano.posicion.x + ex_5_1::kTcpDesdeMano * z.x, tcp.x, 1e-12);
  EXPECT_NEAR(mano.posicion.y + ex_5_1::kTcpDesdeMano * z.y, tcp.y, 1e-12);
  EXPECT_NEAR(mano.posicion.z + ex_5_1::kTcpDesdeMano * z.z, tcp.z, 1e-12);
}

TEST(PlanAgarre, SecuenciaDeEtapas)
{
  const Punto cubo{0.5, -0.2, 0.22}, destino{0.5, 0.2, 0.22};
  const ex_5_1::Alturas a;
  const auto etapas = ex_5_1::etapas_pick_place(cubo, destino, a);
  ASSERT_EQ(etapas.size(), 6u);
  const double h = ex_5_1::kTcpDesdeMano;
  EXPECT_EQ(etapas[1].nombre, "agarre");
  EXPECT_NEAR(etapas[1].pose.posicion.z, cubo.z + h, 1e-12);          // TCP en el centro del cubo
  EXPECT_NEAR(etapas[4].pose.posicion.y, destino.y, 1e-12);
  EXPECT_NEAR(etapas[4].pose.posicion.z, destino.z + a.holgura_soltar + h, 1e-12);
  // Los tramos que bajan o suben sobre el cubo o el destino son rectos (verticales).
  EXPECT_FALSE(etapas[0].cartesiana);
  for (int i : {1, 2, 4, 5}) {
    EXPECT_TRUE(etapas[i].cartesiana);
    EXPECT_NEAR(etapas[i].pose.posicion.x, etapas[i - 1].pose.posicion.x, 1e-12);
    EXPECT_NEAR(etapas[i].pose.posicion.y, etapas[i - 1].pose.posicion.y, 1e-12);
  }
}
