// =============================================================================
// sensores.hpp — lectura de los sensores de MuJoCo, ideal y con ruido.
//
// MuJoCo escribe TODOS los sensores, uno tras otro, en el array d->sensordata.
// Cada sensor i ocupa m->sensor_dim[i] valores a partir de m->sensor_adr[i]:
//   jointpos, jointvel, actuatorfrc → 1 valor;  gyro, accelerometer → 3 (x, y, z).
// Aquí se localizan por nombre una sola vez (constructor) y se leen en cada paso.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <random>

namespace sensores
{

// Una lectura de todos los sensores del modelo servo_imu.xml.
struct Lectura
{
  double encoder = 0.0;      // rad
  double tacometro = 0.0;    // rad/s
  double gyro_y = 0.0;       // rad/s (componente Y del giroscopio)
  double acc_x = 0.0;        // m/s² (componentes X y Z del acelerómetro)
  double acc_z = 0.0;
  double par_motor = 0.0;    // N·m
};

class ModeloSensores
{
public:
  // Localiza los sensores y lee del modelo el ruido (sensor_noise) y los
  // parámetros <numeric> (cuentas del encoder y sesgo del giroscopio).
  // `semilla`: misma semilla = mismo ruido (simulaciones reproducibles).
  ModeloSensores(const mjModel * m, unsigned semilla);

  // Valores tal cual los calcula MuJoCo: sin ruido.
  Lectura ideal(const mjData * d) const;

  // Valores con imperfecciones de sensor real:
  //   encoder  → cuantizado a `cuentas_encoder` por vuelta
  //   tacómetro, acelerómetro → + ruido gaussiano N(0, sensor_noise)
  //   giroscopio → + ruido gaussiano + sesgo constante
  Lectura con_ruido(const mjData * d);

  int cuentas_encoder() const {return cuentas_;}
  double sesgo_giroscopio() const {return sesgo_gyro_;}

private:
  struct Sensor {int adr; double ruido;};
  Sensor buscar(const mjModel * m, const char * nombre, int dim_esperada) const;
  double ruido(double sigma) {return sigma > 0 ? std::normal_distribution<double>(0.0, sigma)(rng_) : 0.0;}

  Sensor encoder_, tacometro_, gyro_, acc_, par_;
  int cuentas_;
  double sesgo_gyro_;
  std::mt19937 rng_;
};

// Valor de un parámetro <numeric name="..."> del modelo.
double leer_numeric(const mjModel * m, const char * nombre);

}  // namespace sensores
