// Implementación de sensores.hpp.
#include "ex_1_3_actuadores_sensores/sensores.hpp"

#include <stdexcept>
#include <string>

#include "ex_1_3_actuadores_sensores/filtros.hpp"

namespace sensores
{

double leer_numeric(const mjModel * m, const char * nombre)
{
  const int id = mj_name2id(m, mjOBJ_NUMERIC, nombre);
  if (id < 0) {throw std::runtime_error(std::string("falta <numeric name=\"") + nombre + "\">");}
  // Igual que los sensores: los datos de todos los <numeric> van seguidos en
  // numeric_data, y cada uno empieza en numeric_adr[id].
  return m->numeric_data[m->numeric_adr[id]];
}

ModeloSensores::Sensor ModeloSensores::buscar(const mjModel * m, const char * nombre,
                                               int dim_esperada) const
{
  const int id = mj_name2id(m, mjOBJ_SENSOR, nombre);
  if (id < 0) {throw std::runtime_error(std::string("falta el sensor '") + nombre + "'");}
  if (m->sensor_dim[id] != dim_esperada) {
    throw std::runtime_error(std::string("dimensión inesperada en el sensor ") + nombre);
  }
  return {m->sensor_adr[id], m->sensor_noise[id]};
}

ModeloSensores::ModeloSensores(const mjModel * m, unsigned semilla)
: encoder_(buscar(m, "encoder", 1)),
  tacometro_(buscar(m, "tacometro", 1)),
  gyro_(buscar(m, "giroscopio", 3)),
  acc_(buscar(m, "acelerometro", 3)),
  par_(buscar(m, "par_motor", 1)),
  cuentas_(static_cast<int>(leer_numeric(m, "cuentas_encoder"))),
  sesgo_gyro_(leer_numeric(m, "sesgo_giroscopio")),
  rng_(semilla)
{
}

Lectura ModeloSensores::ideal(const mjData * d) const
{
  const mjtNum * s = d->sensordata;
  Lectura l;
  l.encoder = s[encoder_.adr];
  l.tacometro = s[tacometro_.adr];
  l.gyro_y = s[gyro_.adr + 1];       // +1: componente Y
  l.acc_x = s[acc_.adr + 0];
  l.acc_z = s[acc_.adr + 2];
  l.par_motor = s[par_.adr];
  return l;
}

Lectura ModeloSensores::con_ruido(const mjData * d)
{
  Lectura l = ideal(d);
  l.encoder = cuantizar(l.encoder, cuentas_);
  l.tacometro += ruido(tacometro_.ruido);
  l.gyro_y += ruido(gyro_.ruido) + sesgo_gyro_;
  l.acc_x += ruido(acc_.ruido);
  l.acc_z += ruido(acc_.ruido);
  return l;
}

}  // namespace sensores
