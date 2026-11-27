// =============================================================================
// control.hpp — tres controladores articulares para un brazo con gravedad.
//
// La dinámica de un robot articulado es (MuJoCo la calcula entera):
//     M(q)·q̈ + c(q, q̇) + g(q) = τ
//       M: matriz de masas (mj_fullM)        c + g: "bias" (d->qfrc_bias)
//
//   PD              τ = Kp·e − Kd·q̇
//   PD + gravedad   τ = Kp·e − Kd·q̇ + qfrc_bias          (cancela c + g)
//   par calculado   τ = M(q)·(q̈_ref + Kp·e + Kd·ė) + qfrc_bias − qfrc_passive
//                   → el error obedece ë + Kd·ė + Kp·e = 0 en CADA joint:
//                     dinámica lineal, desacoplada y elegida por nosotros.
// Con e = q_ref − q.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <string>

namespace control
{

using Vec2 = std::array<double, 2>;

enum class Controlador {PD, PDGravedad, ParCalculado};
const char * nombre(Controlador c);

struct Ganancias
{
  double kp = 100.0;   // ωn² con ωn = 10 rad/s
  double kd = 20.0;    // 2·ζ·ωn con ζ = 1 (amortiguamiento crítico)
};

// Ruta a share/ex_2_3_control_articular/models/brazo_vertical.xml.
std::string ruta_modelo();

// Escribe en d->ctrl el par del controlador para ir a q_ref (en reposo: q̇_ref = q̈_ref = 0).
// Usa el estado actual de d (qpos, qvel, qfrc_bias, qfrc_passive, M): llamar después
// de mj_step1, que los calcula para el estado actual (ver simular_escalon).
void calcular_par(const mjModel * m, mjData * d, Controlador c, const Vec2 & q_ref,
                  const Ganancias & g);

// Métricas de la respuesta a un escalón, por joint.
struct Metricas
{
  Vec2 sobreoscilacion{};   // % del tamaño del escalón
  Vec2 establecimiento{};   // s hasta entrar en la banda del 2 % para siempre (∞ si nunca)
  Vec2 error_final{};       // rad, |q_ref − q| al terminar
};

// Escalón de q0 a q_ref; simula `duracion` s y calcula las métricas.
// Si csv no está vacío, guarda t, q y τ en ese fichero.
Metricas simular_escalon(Controlador c, const Vec2 & q0, const Vec2 & q_ref,
                         double duracion = 3.0, const Ganancias & g = {},
                         const std::string & csv = "");

}  // namespace control
