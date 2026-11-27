// Implementación de control.hpp.
#include "ex_1_3_actuadores_sensores/control.hpp"

#include <cmath>
#include <stdexcept>

namespace sensores
{

Actuador actuador_desde_texto(const std::string & texto)
{
  if (texto == "motor") {return Actuador::Motor;}
  if (texto == "posicion") {return Actuador::Posicion;}
  if (texto == "velocidad") {return Actuador::Velocidad;}
  throw std::invalid_argument("actuador desconocido: " + texto + " (motor|posicion|velocidad)");
}

const char * nombre(Actuador a)
{
  switch (a) {
    case Actuador::Motor: return "motor";
    case Actuador::Posicion: return "posicion";
    case Actuador::Velocidad: return "velocidad";
  }
  return "?";
}

void seleccionar_actuador(mjModel * m, Actuador a)
{
  // Todos los grupos 0-2 desactivados salvo el del actuador elegido.
  const int grupo = static_cast<int>(a);
  m->opt.disableactuator = 0b111 & ~(1 << grupo);
}

double Referencia::posicion(double t) const
{
  return amplitud * std::sin(2.0 * M_PI * frecuencia * t);
}

double Referencia::velocidad(double t) const
{
  return amplitud * 2.0 * M_PI * frecuencia * std::cos(2.0 * M_PI * frecuencia * t);
}

void calcular_mando(const mjModel * m, mjData * d, Actuador a, const Referencia & ref,
                    double t, double theta_est, double omega_est)
{
  (void)m;
  const double q_ref = ref.posicion(t), w_ref = ref.velocidad(t);
  switch (a) {
    case Actuador::Motor: {
      constexpr double kp = 60.0, kd = 4.0;
      // qfrc_bias = gravedad + Coriolis calculados por MuJoCo en el último paso
      // (ejemplo 2.3 lo explica a fondo). Sumarlo "anula" la gravedad.
      const double par = kp * (q_ref - theta_est) + kd * (w_ref - omega_est) + d->qfrc_bias[0];
      d->ctrl[0] = par;   // el motor es el actuador 0 (orden del MJCF)
      break;
    }
    case Actuador::Posicion:
      d->ctrl[1] = q_ref;
      break;
    case Actuador::Velocidad: {
      constexpr double kp_v = 10.0;
      d->ctrl[2] = w_ref + kp_v * (q_ref - theta_est);
      break;
    }
  }
}

}  // namespace sensores
