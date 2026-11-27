// Tests del planificador de trote (sin MuJoCo).
#include <gtest/gtest.h>

#include <cmath>

#include "ex_6_1_go2_trote/trote.hpp"

using go2::Giro;
using go2::Trote;

constexpr double kDt = 0.002;

TEST(Trote, ParesDiagonalesYFraccionDeApoyo)
{
  Trote t;
  const Giro v{0.3, 0.0, 0.0};
  int en_apoyo[go2::kPatas] = {0, 0, 0, 0};
  const int n = static_cast<int>(std::round(10 * t.parametros().periodo / kDt));   // 10 ciclos
  for (int i = 0; i < n; ++i) {
    t.actualizar(kDt, v, v, false);
    const auto & a = t.en_apoyo();
    EXPECT_EQ(a[go2::FR], a[go2::RL]);       // diagonales a la vez
    EXPECT_EQ(a[go2::FL], a[go2::RR]);
    for (int l = 0; l < go2::kPatas; ++l) {en_apoyo[l] += a[l];}
  }
  for (int l = 0; l < go2::kPatas; ++l) {
    EXPECT_NEAR(static_cast<double>(en_apoyo[l]) / n, t.parametros().apoyo, 0.01);
  }
}

TEST(Trote, PieDeApoyoRetrocedeConLaVelocidad)
{
  Trote t;
  const Giro v{0.4, 0.1, 0.0};
  t.actualizar(kDt, v, v, false);             // arranca: FR y RL en apoyo (fase 0)
  ASSERT_TRUE(t.en_apoyo()[go2::FR]);
  const auto antes = t.pies()[go2::FR];
  t.actualizar(kDt, v, v, false);
  EXPECT_NEAR(t.pies()[go2::FR][0] - antes[0], -v[0] * kDt, 1e-12);
  EXPECT_NEAR(t.pies()[go2::FR][1] - antes[1], -v[1] * kDt, 1e-12);
  EXPECT_NEAR(t.pies()[go2::FR][2], -t.parametros().altura_cuerpo, 1e-12);
}

TEST(Trote, VueloTerminaEnElPuntoDeRaibert)
{
  Trote t;
  const Giro v{0.4, 0.0, 0.0};
  const auto & p = t.parametros();
  // FL empieza con fase 0.5 < apoyo → despega en fase = apoyo, aterriza en fase 1.
  double vuelo_max = 0.0;
  bool aterriza = false;
  bool en_vuelo = false;
  go2::Vec3 ultimo{};
  for (int i = 0; i < static_cast<int>(2 * p.periodo / kDt); ++i) {
    t.actualizar(kDt, v, v, false);
    if (!t.en_apoyo()[go2::FL]) {
      en_vuelo = true;
      ultimo = t.pies()[go2::FL];
      vuelo_max = std::max(vuelo_max, ultimo[2] + p.altura_cuerpo);
    } else if (en_vuelo) {
      aterriza = true;
      break;
    }
  }
  ASSERT_TRUE(aterriza);
  const auto n = t.pie_nominal(go2::FL);
  // Con medida = plan, Raibert: nominal + v·T_apoyo/2 (± un paso de integración).
  EXPECT_NEAR(ultimo[0], n[0] + 0.5 * p.apoyo * p.periodo * v[0], 2e-3);
  EXPECT_NEAR(ultimo[1], n[1], 1e-9);
  EXPECT_NEAR(vuelo_max, p.altura_paso, 1e-3);
}

TEST(Trote, SeParaConMandoNulo)
{
  Trote t;
  const Giro v{0.3, 0.0, 0.2}, cero{0, 0, 0};
  for (int i = 0; i < 500; ++i) {t.actualizar(kDt, v, v, false);}
  EXPECT_TRUE(t.andando());
  for (int i = 0; i < 1000; ++i) {t.actualizar(kDt, cero, cero, true);}
  EXPECT_FALSE(t.andando());
  for (int l = 0; l < go2::kPatas; ++l) {EXPECT_TRUE(t.en_apoyo()[l]);}
}

TEST(Utilidades, LazoPIySaturacion)
{
  go2::LazoPI lazo{0.1, 2.0, 0.6};
  double u = 0.0;
  for (int i = 0; i < 10000; ++i) {u = lazo.corregir(1.0, 0.0, kDt);}
  EXPECT_NEAR(lazo.integral, 0.6, 1e-12);              // integrador saturado
  EXPECT_NEAR(u, 0.1 * 1.0 + 0.6, 1e-12);
  EXPECT_NEAR(go2::limitar_tasa(0.0, 1.0, 1.0, 0.1), 0.1, 1e-12);
  EXPECT_NEAR(go2::limitar_tasa(0.0, 0.05, 1.0, 0.1), 0.05, 1e-12);
}
