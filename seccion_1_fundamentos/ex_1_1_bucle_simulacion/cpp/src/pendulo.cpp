// Implementación de pendulo.hpp. Cada función tiene su gemela en python/pendulo.py.
#include "ex_1_1_bucle_simulacion/pendulo.hpp"

#include <ament_index_cpp/get_package_share_path.hpp>

#include <cmath>
#include <numeric>
#include <stdexcept>

namespace pendulo
{

std::string ruta_modelo()
{
  return (ament_index_cpp::get_package_share_path("ex_1_1_bucle_simulacion") / "models" /
         "pendulo.xml").string();
}

Parametros parametros_fisicos(const mjModel * m)
{
  // mj_forward calcula todas las magnitudes que dependen de la posición
  // (incluida la matriz de masas M(q)) sin avanzar el tiempo.
  DataPtr d(mj_makeData(m));
  mj_forward(m, d.get());

  // mj_fullM convierte la matriz de masas del formato disperso interno
  // (d->M) a una matriz densa nv×nv. Con un único grado de libertad, M es la
  // inercia respecto a la bisagra.
  std::vector<mjtNum> matriz(static_cast<size_t>(m->nv * m->nv));
  mj_fullM(m, d.get(), matriz.data());

  const int cuerpo = mj_name2id(m, mjOBJ_BODY, "pendulo");
  if (cuerpo < 0) {throw std::runtime_error("el modelo no tiene el cuerpo 'pendulo'");}
  // body_ipos: posición del centro de masas en el marco del cuerpo (3 valores por cuerpo).
  const mjtNum * ipos = m->body_ipos + 3 * cuerpo;
  return {matriz[0], m->body_mass[cuerpo], mju_norm3(ipos), mju_norm3(m->opt.gravity)};
}

double periodo_angulos_pequenos(const mjModel * m)
{
  const Parametros p = parametros_fisicos(m);
  return 2.0 * M_PI * std::sqrt(p.inercia / (p.masa * p.gravedad * p.distancia));
}

double integral_eliptica_k(double k)
{
  // Media aritmético-geométrica: a y b convergen al mismo valor muy deprisa.
  double a = 1.0, b = std::sqrt(1.0 - k * k);
  while (std::abs(a - b) > 1e-15) {
    const double a_nuevo = (a + b) / 2.0;
    b = std::sqrt(a * b);
    a = a_nuevo;
  }
  return M_PI / (2.0 * a);
}

double periodo_exacto(const mjModel * m, double theta0)
{
  const double k = std::sin(theta0 / 2.0);
  return periodo_angulos_pequenos(m) * 2.0 * integral_eliptica_k(k) / M_PI;
}

Trayectoria simular(const mjModel * m, double theta0, double duracion)
{
  DataPtr d(mj_makeData(m));
  d->qpos[0] = theta0;   // condición inicial: ángulo...
  d->qvel[0] = 0.0;      // ...y velocidad nula

  // Número de pasos entero: comparar d->time con la duración acumularía
  // errores de redondeo.
  const auto pasos = static_cast<size_t>(std::llround(duracion / m->opt.timestep));
  Trayectoria tray;
  tray.tiempos.reserve(pasos);
  tray.angulos.reserve(pasos);
  for (size_t i = 0; i < pasos; ++i) {
    mj_step(m, d.get());
    tray.tiempos.push_back(d->time);
    tray.angulos.push_back(d->qpos[0]);
  }
  return tray;
}

std::vector<double> cruces_ascendentes(const std::vector<double> & t,
                                       const std::vector<double> & x)
{
  std::vector<double> cruces;
  for (size_t i = 0; i + 1 < x.size(); ++i) {
    if (x[i] < 0.0 && x[i + 1] >= 0.0) {
      // Interpolación lineal entre las muestras i e i+1.
      const double fraccion = -x[i] / (x[i + 1] - x[i]);
      cruces.push_back(t[i] + fraccion * (t[i + 1] - t[i]));
    }
  }
  return cruces;
}

double periodo_medido(const Trayectoria & tray)
{
  const std::vector<double> c = cruces_ascendentes(tray.tiempos, tray.angulos);
  if (c.size() < 2) {
    throw std::runtime_error("simulación demasiado corta: menos de dos cruces por cero");
  }
  // Media de las diferencias entre cruces consecutivos = (último − primero)/(n − 1).
  return (c.back() - c.front()) / static_cast<double>(c.size() - 1);
}

}  // namespace pendulo
