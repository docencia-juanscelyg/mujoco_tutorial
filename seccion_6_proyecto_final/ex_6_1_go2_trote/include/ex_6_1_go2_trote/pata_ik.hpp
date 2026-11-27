// Ejemplo 6.1 — Cinemática de una pata del Unitree Go2 (sin ROS ni MuJoCo).
//
// Cada pata tiene tres articulaciones (geometría del MJCF de Menagerie, go2.xml):
//   abducción (eje X) en la cadera, situada en (±0.1934, ±0.0465, 0) del cuerpo;
//   cadera    (eje Y) a ±0.0955 m en Y de la abducción;
//   rodilla   (eje Y) 0.213 m por debajo; el pie está 0.213 m más abajo (y 2 mm hacia atrás).
//
//   pie = cadera + Rx(q1) · [ (0, ±d, 0) + Ry(q2) · ( (0, 0, −L2) + Ry(q3) · (−lx, 0, −lz) ) ]
//
// La inversa es analítica: primero la abducción (el pie debe quedar en el plano
// de la pata, a distancia d del eje X) y luego un brazo 2R en ese plano.
#pragma once

#include <array>

namespace go2
{

using Vec3 = std::array<double, 3>;

// Orden de patas de Menagerie / Unitree: delantera derecha, delantera izquierda,
// trasera derecha, trasera izquierda.
enum Pata { FR = 0, FL = 1, RR = 2, RL = 3 };
constexpr int kPatas = 4;
constexpr const char * kNombrePata[kPatas] = {"FR", "FL", "RR", "RL"};

struct GeometriaPata
{
  double x_cadera = 0.1934;    // m
  double y_cadera = 0.0465;
  double d_muslo = 0.0955;     // separación lateral del muslo respecto al eje de abducción
  double l_muslo = 0.213;
  double l_pierna_z = 0.213;   // vector rodilla → pie: (−l_pierna_x, 0, −l_pierna_z)
  double l_pierna_x = 0.002;
};

int lado(int pata);     // +1 izquierda, −1 derecha
int frente(int pata);   // +1 delantera, −1 trasera

// Posición de la abducción en el marco del cuerpo.
Vec3 posicion_cadera(int pata, const GeometriaPata & g = {});

// Posición del pie (centro de la esfera) en el marco del cuerpo.
Vec3 fk_pata(int pata, const Vec3 & q, const GeometriaPata & g = {});

// Ángulos (abducción, cadera, rodilla) que llevan el pie a `pie` (marco del cuerpo),
// con la rodilla doblada hacia atrás (q3 < 0) y el pie por debajo de la cadera.
// Si el punto está fuera de alcance devuelve la solución más cercana (pierna estirada).
Vec3 ik_pata(int pata, const Vec3 & pie, const GeometriaPata & g = {});

}  // namespace go2
