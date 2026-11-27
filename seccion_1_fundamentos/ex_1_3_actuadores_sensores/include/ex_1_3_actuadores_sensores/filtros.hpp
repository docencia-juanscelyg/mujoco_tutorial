// =============================================================================
// filtros.hpp — procesado de señales de sensores. No depende de MuJoCo.
//
// Separarlo de la simulación permite probar cada filtro con señales
// sintéticas (test/test_unit_filtros.cpp).
// =============================================================================
#pragma once

#include <vector>

namespace sensores
{

// Redondea un ángulo a la resolución de un encoder de `cuentas` por vuelta.
// El error de cuantización es como mucho media cuenta: π/cuentas rad.
double cuantizar(double angulo, int cuentas);

// Inclinación (rad) a partir del acelerómetro, para un giro alrededor de Y.
// En reposo el acelerómetro mide la reacción a la gravedad, g·(−sin θ, 0, cos θ)
// en el marco del sensor, así que θ = atan2(−a_x, a_z).
double inclinacion_acelerometro(double ax, double az);

// Filtro paso bajo de primer orden: y += α·(x − y), con α = dt/(τ + dt).
// τ (s) es la constante de tiempo: más grande = más suave y más retraso.
class FiltroPasoBajo
{
public:
  explicit FiltroPasoBajo(double tau);
  double actualizar(double x, double dt);
  double valor() const {return y_;}

private:
  double tau_;
  double y_ = 0.0;
  bool iniciado_ = false;
};

// Filtro complementario para estimar un ángulo con giroscopio + acelerómetro:
//   θ ← α·(θ + ω·dt) + (1 − α)·θ_acc,   α = τ/(τ + dt)
// - El giroscopio (integrado) es fiable a corto plazo, pero su sesgo hace que
//   el ángulo integrado derive sin límite.
// - El acelerómetro no deriva, pero es ruidoso.
// El filtro toma las frecuencias altas del primero y las bajas del segundo.
class FiltroComplementario
{
public:
  explicit FiltroComplementario(double tau);
  double actualizar(double omega, double angulo_acc, double dt);
  double valor() const {return theta_;}

private:
  double tau_;
  double theta_ = 0.0;
  bool iniciado_ = false;
};

// Raíz del error cuadrático medio entre dos señales del mismo tamaño.
double rms_error(const std::vector<double> & a, const std::vector<double> & b);

}  // namespace sensores
