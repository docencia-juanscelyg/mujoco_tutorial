// Integración sin ROS: el controlador mueve el Go2 en MuJoCo (más rápido que el tiempo real).
#include <gtest/gtest.h>

#include <cmath>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_6_1_go2_trote/controlador_go2.hpp"

namespace
{

struct Resultado
{
  double x, y, yaw, giro, z_min, inclinacion_max;
};

double yaw_de(const mjtNum * q) {return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));}

// Simula `segundos` con el mando dado (tras 1 s de pie) y mide.
Resultado simular(const go2::Giro & mando, double segundos)
{
  auto m = hola_mujoco::cargar_modelo(MJCF_GO2);
  hola_mujoco::DataPtr d(mj_makeData(m.get()));
  go2::ControladorGo2 control(m.get());
  control.colocar_de_pie(m.get(), d.get());
  const double dt = m->opt.timestep;
  Resultado r{0, 0, 0, 0, 1e9, 0};
  double yaw_prev = 0.0;
  const long n = std::lround((1.0 + segundos) / dt);
  for (long i = 0; i < n; ++i) {
    const bool andar = i * dt >= 1.0;
    control.calcular(m.get(), d.get(), dt, andar ? mando : go2::Giro{0, 0, 0});
    mj_step(m.get(), d.get());
    const mjtNum * q = d->qpos;
    const double yaw = yaw_de(q + 3);
    r.giro += std::remainder(yaw - yaw_prev, 2 * M_PI);
    yaw_prev = yaw;
    if (andar) {
      r.z_min = std::min(r.z_min, q[2]);
      // Inclinación: ángulo entre el eje Z del cuerpo y la vertical (xmat[8] = R_zz).
      const double rzz = d->xmat[9 * control.cuerpo() + 8];
      r.inclinacion_max = std::max(r.inclinacion_max, std::acos(std::min(1.0, rzz)));
    }
  }
  r.x = d->qpos[0];
  r.y = d->qpos[1];
  r.yaw = yaw_prev;
  return r;
}

}  // namespace

TEST(Caminar, Recto)
{
  const auto r = simular({0.4, 0.0, 0.0}, 8.0);
  EXPECT_GT(r.x, 2.0) << "avanza " << r.x << " m";        // > 1 m pedido en el plan, holgado
  EXPECT_LT(std::abs(r.y), 0.3);
  EXPECT_GT(r.z_min, 0.22);
  EXPECT_LT(r.inclinacion_max, 0.2);
}

TEST(Caminar, Curva)
{
  const auto r = simular({0.2, 0.0, 0.6}, 6.0);
  EXPECT_GT(r.giro, 2.5) << "gira " << r.giro << " rad";   // 3.6 rad pedidos
  EXPECT_GT(r.z_min, 0.22);
  EXPECT_LT(r.inclinacion_max, 0.2);
}

TEST(Caminar, QuietoSeQuedaQuieto)
{
  const auto r = simular({0.0, 0.0, 0.0}, 3.0);
  EXPECT_LT(std::hypot(r.x, r.y), 0.02);
  EXPECT_GT(r.z_min, 0.25);
}
