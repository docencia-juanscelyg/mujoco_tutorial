// =============================================================================
// jacobianos.hpp — tres formas de obtener el jacobiano del efector.
//
// El jacobiano J(q) relaciona velocidades articulares y velocidad del efector:
//     [ v ]   [ Jp ]
//     [ ω ] = [ Jr ] · q̇        Jp, Jr: 3×nv (traslación y rotación)
//
//   1. MuJoCo:     mj_jacSite, exacto y barato (lo usaremos siempre).
//   2. Numérico:   diferencias finitas centradas sobre mj_kinematics.
//   3. Analítico:  derivando a mano la cinemática del brazo RRR.
// Los tres deben coincidir: así se valida que entendemos qué calcula MuJoCo.
//
// Las matrices son std::array<double, 9> en orden por filas (fila 0 = eje X),
// igual que el formato de MuJoCo para nv = 3.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <string>

namespace jacobianos
{

using Mat3 = std::array<double, 9>;    // 3×3 por filas
using Vec3 = std::array<double, 3>;

struct Jacobiano
{
  Mat3 traslacion{};   // Jp: ∂p/∂q
  Mat3 rotacion{};     // Jr: ω = Jr·q̇
};

// Ruta a share/ex_2_1_jacobianos/models/brazo_3r.xml.
std::string ruta_modelo();

// Geometría del brazo leída del modelo (no escrita a mano).
struct Geometria
{
  double h;    // altura del eje del hombro sobre el origen del mundo
  double l2;   // longitud del brazo
  double l3;   // longitud del antebrazo
};
Geometria leer_geometria(const mjModel * m);

// Cinemática directa con MuJoCo: posición global del site "efector".
Vec3 posicion_efector(const mjModel * m, mjData * d, const Vec3 & q);

// 1. Jacobiano de MuJoCo (mj_jacSite) en la configuración q.
Jacobiano jacobiano_mujoco(const mjModel * m, mjData * d, const Vec3 & q);

// 2. Jacobiano por diferencias finitas centradas con paso eps.
Jacobiano jacobiano_numerico(const mjModel * m, mjData * d, const Vec3 & q, double eps = 1e-6);

// 3. Jacobiano analítico del brazo RRR.
Jacobiano jacobiano_analitico(const Geometria & g, const Vec3 & q);

// Mayor diferencia en valor absoluto entre dos matrices.
double diferencia_maxima(const Mat3 & a, const Mat3 & b);

// Manipulabilidad de Yoshikawa w = √det(Jp·Jpᵀ) = |det Jp| (Jp cuadrada).
// w = 0 en una singularidad: el efector pierde una dirección de movimiento.
double manipulabilidad(const Mat3 & jp);

}  // namespace jacobianos
