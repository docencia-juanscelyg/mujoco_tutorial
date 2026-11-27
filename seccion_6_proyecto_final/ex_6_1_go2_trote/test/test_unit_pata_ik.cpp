// Tests de la cinemática de la pata: IK∘FK y FK frente a MuJoCo.
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <string>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_6_1_go2_trote/pata_ik.hpp"

using go2::Vec3;

// Ángulos aleatorios en un rango de trabajo con el pie POR DEBAJO de la cadera
// (la condición con la que ik_pata elige la solución de la abducción).
// Con q2 = −0.3 y q3 = −2.6, por ejemplo, el pie quedaría por encima.
static Vec3 angulos(std::mt19937 & rng)
{
  std::uniform_real_distribution<double> q1(-0.5, 0.5), q2(-0.2, 1.4), q3(-2.4, -0.9);
  return {q1(rng), q2(rng), q3(rng)};
}

TEST(PataIk, IkDeshaceFk)
{
  std::mt19937 rng(7);
  for (int pata = 0; pata < go2::kPatas; ++pata) {
    for (int i = 0; i < 500; ++i) {
      const Vec3 q = angulos(rng);
      const Vec3 q_ik = go2::ik_pata(pata, go2::fk_pata(pata, q));
      for (int k = 0; k < 3; ++k) {EXPECT_NEAR(q_ik[k], q[k], 1e-9) << "pata " << pata;}
    }
  }
}

TEST(PataIk, FkIgualQueMujoco)
{
  auto m = hola_mujoco::cargar_modelo(MJCF_GO2);
  hola_mujoco::DataPtr d(mj_makeData(m.get()));
  std::mt19937 rng(3);
  const char * art[3] = {"hip", "thigh", "calf"};
  for (int i = 0; i < 50; ++i) {
    mj_resetData(m.get(), d.get());          // base en el origen, sin girar
    Vec3 q[go2::kPatas];
    for (int l = 0; l < go2::kPatas; ++l) {
      q[l] = angulos(rng);
      for (int k = 0; k < 3; ++k) {
        const std::string n = std::string(go2::kNombrePata[l]) + "_" + art[k] + "_joint";
        d->qpos[m->jnt_qposadr[mj_name2id(m.get(), mjOBJ_JOINT, n.c_str())]] = q[l][k];
      }
    }
    mj_forward(m.get(), d.get());
    const mjtNum * base = d->xpos + 3 * mj_name2id(m.get(), mjOBJ_BODY, "base");
    for (int l = 0; l < go2::kPatas; ++l) {
      const int pierna = mj_name2id(m.get(), mjOBJ_BODY, (std::string(go2::kNombrePata[l]) + "_calf").c_str());
      int pie = -1;
      for (int g = 0; g < m->ngeom; ++g) {
        if (m->geom_bodyid[g] == pierna && m->geom_type[g] == mjGEOM_SPHERE) {pie = g;}
      }
      ASSERT_GE(pie, 0);
      const Vec3 p = go2::fk_pata(l, q[l]);
      for (int k = 0; k < 3; ++k) {
        EXPECT_NEAR(p[k], d->geom_xpos[3 * pie + k] - base[k], 1e-9) << go2::kNombrePata[l];
      }
    }
  }
}

TEST(PataIk, SimetriaIzquierdaDerecha)
{
  const Vec3 q{0.2, 0.8, -1.6};
  const Vec3 fl = go2::fk_pata(go2::FL, q);
  const Vec3 fr = go2::fk_pata(go2::FR, {-q[0], q[1], q[2]});
  EXPECT_NEAR(fl[0], fr[0], 1e-12);
  EXPECT_NEAR(fl[1], -fr[1], 1e-12);
  EXPECT_NEAR(fl[2], fr[2], 1e-12);
}
