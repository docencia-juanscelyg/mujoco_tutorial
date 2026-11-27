// Ejemplo 5.1 — Geometría del pick & place (ver plan_agarre.hpp).
#include "ex_5_1_moveit_pick_place/plan_agarre.hpp"

#include <cmath>

namespace ex_5_1
{

std::array<double, 4> orientacion_hacia_abajo(double yaw)
{
  // Rx(π) = (x=1, y=0, z=0, w=0);  Rz(yaw) = (0, 0, sin(yaw/2), cos(yaw/2)).
  // Producto de Hamilton Rz · Rx:
  const double s = std::sin(yaw / 2), c = std::cos(yaw / 2);
  return {c, s, 0.0, 0.0};   // (x, y, z, w)
}

PoseMano mano_para_tcp(const Punto & tcp, double yaw)
{
  // La mano mira hacia abajo: su origen está kTcpDesdeMano por encima del TCP.
  return {{tcp.x, tcp.y, tcp.z + kTcpDesdeMano}, orientacion_hacia_abajo(yaw)};
}

std::vector<Etapa> etapas_pick_place(const Punto & cubo, const Punto & destino,
                                     const Alturas & a)
{
  const Punto encima_cubo{cubo.x, cubo.y, cubo.z + a.aproximacion};
  const Punto elevado{cubo.x, cubo.y, cubo.z + a.elevacion};
  const Punto encima_destino{destino.x, destino.y, destino.z + a.elevacion};
  const Punto soltar{destino.x, destino.y, destino.z + a.holgura_soltar};
  const Punto retirada{destino.x, destino.y, destino.z + a.aproximacion};
  return {
    {"pre-agarre", mano_para_tcp(encima_cubo), false},       // OMPL: desde "ready"
    {"agarre", mano_para_tcp(cubo), true},                   // bajar en línea recta
    // (cerrar pinza)
    {"elevar", mano_para_tcp(elevado), true},                // subir en línea recta
    {"pre-colocación", mano_para_tcp(encima_destino), false},  // OMPL con el cubo cogido
    {"colocar", mano_para_tcp(soltar), true},
    // (abrir pinza)
    {"retirada", mano_para_tcp(retirada), true},
  };
}

}  // namespace ex_5_1
