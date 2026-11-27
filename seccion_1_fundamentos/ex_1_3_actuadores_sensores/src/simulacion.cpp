// Implementación de simulacion.hpp.
#include "ex_1_3_actuadores_sensores/simulacion.hpp"

#include <ament_index_cpp/get_package_share_path.hpp>

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <vector>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_1_3_actuadores_sensores/filtros.hpp"
#include "ex_1_3_actuadores_sensores/sensores.hpp"

namespace sensores
{

std::string ruta_modelo()
{
  return (ament_index_cpp::get_package_share_path("ex_1_3_actuadores_sensores") / "models" /
         "servo_imu.xml").string();
}

Resultados simular(const Opciones & op)
{
  hola_mujoco::ModelPtr m = hola_mujoco::cargar_modelo(ruta_modelo());
  hola_mujoco::DataPtr d(mj_makeData(m.get()));
  seleccionar_actuador(m.get(), op.actuador);   // modifica el modelo: por eso no es const
  mj_forward(m.get(), d.get());                 // sensores válidos antes del primer paso

  ModeloSensores sens(m.get(), op.semilla);
  FiltroComplementario complementario(op.tau_complementario);
  FiltroPasoBajo paso_bajo(op.tau_velocidad);
  const Referencia ref;
  const double dt = m->opt.timestep;

  // Estado de las estimaciones.
  double theta_gyro = 0.0;          // integral del giroscopio (arranca en el valor real: 0)
  double encoder_anterior = 0.0;
  // Señales registradas, una muestra por paso.
  std::vector<double> real, real_vel, ref_q, enc, acc, gyro, comp, vel_der, vel_fil, taco;

  std::ofstream csv;
  if (!op.csv.empty()) {
    csv.open(op.csv);
    if (!csv) {throw std::runtime_error("no se puede escribir " + op.csv);}
    csv << "t,theta_real,theta_ref,encoder,theta_acc,theta_gyro,theta_comp,"
      "omega_real,omega_derivada,omega_filtrada,tacometro,par\n";
  }

  const auto pasos = static_cast<size_t>(std::llround(op.duracion / dt));
  for (size_t i = 0; i < pasos; ++i) {
    // 1. MEDIR: sensores del estado actual (MuJoCo los calculó en el último paso).
    const Lectura l = sens.con_ruido(d.get());
    const Lectura v = sens.ideal(d.get());          // "verdad" para evaluar

    // 2. ESTIMAR
    const double theta_acc = inclinacion_acelerometro(l.acc_x, l.acc_z);
    theta_gyro += l.gyro_y * dt;
    const double theta_comp = complementario.actualizar(l.gyro_y, theta_acc, dt);
    const double omega_der = i == 0 ? 0.0 : (l.encoder - encoder_anterior) / dt;
    encoder_anterior = l.encoder;
    const double omega_fil = paso_bajo.actualizar(omega_der, dt);

    // 3. CONTROLAR con lo estimado (encoder + velocidad filtrada).
    calcular_mando(m.get(), d.get(), op.actuador, ref, d->time, l.encoder, omega_fil);

    // 4. Registrar (se descartan los 0.5 s iniciales: transitorio de los filtros).
    if (d->time >= 0.5) {
      real.push_back(v.encoder);
      real_vel.push_back(v.tacometro);
      ref_q.push_back(ref.posicion(d->time));
      enc.push_back(l.encoder);
      acc.push_back(theta_acc);
      gyro.push_back(theta_gyro);
      comp.push_back(theta_comp);
      vel_der.push_back(omega_der);
      vel_fil.push_back(omega_fil);
      taco.push_back(l.tacometro);
    }
    if (csv) {
      csv << d->time << ',' << v.encoder << ',' << ref.posicion(d->time) << ',' << l.encoder
          << ',' << theta_acc << ',' << theta_gyro << ',' << theta_comp << ',' << v.tacometro
          << ',' << omega_der << ',' << omega_fil << ',' << l.tacometro << ',' << v.par_motor
          << '\n';
    }

    // 5. AVANZAR la física un paso (también recalcula los sensores).
    mj_step(m.get(), d.get());
  }

  Resultados r;
  r.seguimiento = rms_error(real, ref_q);
  r.encoder = rms_error(enc, real);
  r.acelerometro = rms_error(acc, real);
  r.giroscopio = rms_error(gyro, real);
  r.complementario = rms_error(comp, real);
  r.vel_derivada = rms_error(vel_der, real_vel);
  r.vel_filtrada = rms_error(vel_fil, real_vel);
  r.tacometro = rms_error(taco, real_vel);
  return r;
}

}  // namespace sensores
