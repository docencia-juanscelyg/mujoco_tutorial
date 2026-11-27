// Ejemplo 5.1 — Geometría del pick & place, sin ROS ni MoveIt (se prueba con gtest).
//
// La tarea se describe con poses del TCP (centro entre las yemas de los dedos).
// MoveIt planifica para un link del robot, "panda_hand", que está 10.34 cm por
// encima del TCP a lo largo de su eje Z. Con la pinza apuntando hacia abajo
// (Z de la mano = −Z del mundo), la mano queda 10.34 cm por ENCIMA del TCP.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace ex_5_1
{

constexpr double kTcpDesdeMano = 0.1034;  // m, distancia panda_hand → TCP (eje Z de la mano)

struct Punto
{
  double x, y, z;
};

// Pose de "panda_hand": posición y cuaternión (x, y, z, w) como geometry_msgs.
struct PoseMano
{
  Punto posicion;
  std::array<double, 4> cuaternion;  // x, y, z, w
};

// Cuaternión de una mano que apunta hacia abajo y gira `yaw` alrededor de Z del mundo:
// q = Rz(yaw) · Rx(π).
std::array<double, 4> orientacion_hacia_abajo(double yaw);

// Pose de panda_hand que pone el TCP en `tcp` apuntando hacia abajo.
PoseMano mano_para_tcp(const Punto & tcp, double yaw = 0.0);

// Una etapa de la tarea: nombre, pose de la mano y cómo se llega a ella.
struct Etapa
{
  std::string nombre;
  PoseMano pose;
  bool cartesiana;   // true: línea recta (computeCartesianPath); false: planificador (OMPL)
};

// Alturas de la tarea (m), medidas sobre el centro del cubo.
struct Alturas
{
  double aproximacion = 0.12;   // pre-agarre y retirada
  double elevacion = 0.15;      // con el cubo cogido
  double holgura_soltar = 0.004;  // el cubo se suelta a 4 mm del tablero
};

// Secuencia de poses del pick & place: del cubo (centro) al destino (centro, a la
// misma altura que el cubo sobre la mesa). Las acciones de la pinza van entre etapas.
std::vector<Etapa> etapas_pick_place(const Punto & cubo, const Punto & destino,
                                     const Alturas & alturas = Alturas{});

}  // namespace ex_5_1
