// =============================================================================
// control.hpp — elegir actuador y calcular su mando (d->ctrl).
//
// El modelo tiene tres actuadores sobre la misma articulación, cada uno en un
// grupo (atributo group del MJCF). Para usar solo uno se desactivan los demás
// con la máscara de bits m->opt.disableactuator: bit g a 1 = grupo g desactivado.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <string>

namespace sensores
{

enum class Actuador {Motor = 0, Posicion = 1, Velocidad = 2};   // valor = grupo en el MJCF

// "motor" | "posicion" | "velocidad" → Actuador. Lanza std::invalid_argument.
Actuador actuador_desde_texto(const std::string & texto);
const char * nombre(Actuador a);

// Activa solo el grupo del actuador elegido.
void seleccionar_actuador(mjModel * m, Actuador a);

// Trayectoria de referencia: θ_ref(t) = A·sin(2π f t) y su derivada.
struct Referencia
{
  double amplitud = 0.8;    // rad
  double frecuencia = 0.5;  // Hz
  double posicion(double t) const;
  double velocidad(double t) const;
};

// Escribe d->ctrl para seguir la referencia con el actuador elegido.
//   Motor:     par = Kp·(θ_ref − θ̂) + Kd·(θ̇_ref − θ̇̂) + compensación de gravedad.
//              Usa la ESTIMACIÓN (θ̂, θ̇̂) de los sensores: control realista.
//   Posición:  ctrl = θ_ref. El servo de MuJoCo usa el estado real internamente.
//   Velocidad: ctrl = θ̇_ref + Kp_v·(θ_ref − θ̂). Lazo de posición externo sobre el servo.
void calcular_mando(const mjModel * m, mjData * d, Actuador a, const Referencia & ref,
                    double t, double theta_est, double omega_est);

}  // namespace sensores
