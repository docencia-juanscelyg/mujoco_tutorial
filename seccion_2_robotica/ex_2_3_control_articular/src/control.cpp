// Implementación de control.hpp.
#include "ex_2_3_control_articular/control.hpp"

#include <ament_index_cpp/get_package_share_path.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <vector>

#include "ex_0_4_hola_mujoco/simulacion.hpp"

namespace control
{

const char * nombre(Controlador c)
{
  switch (c) {
    case Controlador::PD: return "PD";
    case Controlador::PDGravedad: return "PD+gravedad";
    case Controlador::ParCalculado: return "par calculado";
  }
  return "?";
}

std::string ruta_modelo()
{
  return (ament_index_cpp::get_package_share_path("ex_2_3_control_articular") / "models" /
         "brazo_vertical.xml").string();
}

void calcular_par(const mjModel * m, mjData * d, Controlador c, const Vec2 & q_ref,
                  const Ganancias & g)
{
  const Vec2 e = {q_ref[0] - d->qpos[0], q_ref[1] - d->qpos[1]};
  switch (c) {
    case Controlador::PD:
      for (int i = 0; i < 2; ++i) {d->ctrl[i] = g.kp * e[i] - g.kd * d->qvel[i];}
      break;
    case Controlador::PDGravedad:
      // qfrc_bias = c(q, q̇) + g(q), calculado por MuJoCo en el último mj_step/mj_forward.
      for (int i = 0; i < 2; ++i) {
        d->ctrl[i] = g.kp * e[i] - g.kd * d->qvel[i] + d->qfrc_bias[i];
      }
      break;
    case Controlador::ParCalculado: {
      // Aceleración deseada en espacio articular: q̈* = Kp·e + Kd·ė (con q̇_ref = 0).
      mjtNum qdd[2], tau[2];
      for (int i = 0; i < 2; ++i) {qdd[i] = g.kp * e[i] - g.kd * d->qvel[i];}
      // τ = M·q̈* + bias. mj_mulM multiplica por M sin construir la matriz densa.
      mj_mulM(m, d, tau, qdd);
      // − qfrc_passive: el amortiguamiento de las joints (damping del MJCF) también
      // forma parte de la dinámica; se compensa para que el error siga EXACTAMENTE
      // ë + Kd·ė + Kp·e = 0.
      for (int i = 0; i < 2; ++i) {d->ctrl[i] = tau[i] + d->qfrc_bias[i] - d->qfrc_passive[i];}
      break;
    }
  }
}

Metricas simular_escalon(Controlador c, const Vec2 & q0, const Vec2 & q_ref, double duracion,
                         const Ganancias & g, const std::string & csv)
{
  hola_mujoco::ModelPtr m = hola_mujoco::cargar_modelo(ruta_modelo());
  hola_mujoco::DataPtr d(mj_makeData(m.get()));
  d->qpos[0] = q0[0];
  d->qpos[1] = q0[1];

  std::ofstream f;
  if (!csv.empty()) {
    f.open(csv);
    if (!f) {throw std::runtime_error("no se puede escribir " + csv);}
    f << "t,q1,q2,tau1,tau2\n";
  }

  const auto pasos = static_cast<size_t>(std::llround(duracion / m->opt.timestep));
  std::vector<double> t(pasos);
  std::array<std::vector<double>, 2> q{std::vector<double>(pasos), std::vector<double>(pasos)};
  for (size_t k = 0; k < pasos; ++k) {
    // mj_step dividido en dos: mj_step1 calcula todo lo que depende del estado
    // ACTUAL (M, qfrc_bias, qfrc_passive...), el controlador lo usa para escribir
    // ctrl, y mj_step2 termina el paso con ese ctrl. Con un solo mj_step, el
    // controlador vería qfrc_bias del paso anterior.
    mj_step1(m.get(), d.get());
    calcular_par(m.get(), d.get(), c, q_ref, g);
    mj_step2(m.get(), d.get());
    t[k] = d->time;
    q[0][k] = d->qpos[0];
    q[1][k] = d->qpos[1];
    if (f) {f << d->time << ',' << d->qpos[0] << ',' << d->qpos[1] << ',' << d->ctrl[0] << ','
              << d->ctrl[1] << '\n';}
  }

  Metricas r;
  for (int i = 0; i < 2; ++i) {
    const double salto = q_ref[i] - q0[i];
    const double signo = salto >= 0 ? 1.0 : -1.0;
    // Sobreoscilación: cuánto se pasa del objetivo, en % del escalón.
    double pico = 0.0;
    for (double v : q[i]) {pico = std::max(pico, signo * (v - q_ref[i]));}
    r.sobreoscilacion[i] = std::abs(salto) > 0 ? 100.0 * pico / std::abs(salto) : 0.0;
    // Establecimiento: último instante FUERA de la banda del 2 %.
    const double banda = 0.02 * std::abs(salto);
    r.establecimiento[i] = 0.0;
    for (size_t k = 0; k < pasos; ++k) {
      if (std::abs(q[i][k] - q_ref[i]) > banda) {r.establecimiento[i] = t[k];}
    }
    r.error_final[i] = std::abs(q_ref[i] - q[i].back());
    // Si termina fuera de la banda, no se establece nunca: infinito.
    if (r.error_final[i] > banda) {r.establecimiento[i] = INFINITY;}
  }
  return r;
}

}  // namespace control
