// Implementación de filtros.hpp.
#include "ex_1_3_actuadores_sensores/filtros.hpp"

#include <cmath>
#include <stdexcept>

namespace sensores
{

double cuantizar(double angulo, int cuentas)
{
  const double resolucion = 2.0 * M_PI / cuentas;   // rad por cuenta
  return std::round(angulo / resolucion) * resolucion;
}

double inclinacion_acelerometro(double ax, double az)
{
  return std::atan2(-ax, az);
}

FiltroPasoBajo::FiltroPasoBajo(double tau)
: tau_(tau) {}

double FiltroPasoBajo::actualizar(double x, double dt)
{
  if (!iniciado_) {         // la primera muestra inicializa el filtro (sin transitorio)
    y_ = x;
    iniciado_ = true;
    return y_;
  }
  const double alfa = dt / (tau_ + dt);
  y_ += alfa * (x - y_);
  return y_;
}

FiltroComplementario::FiltroComplementario(double tau)
: tau_(tau) {}

double FiltroComplementario::actualizar(double omega, double angulo_acc, double dt)
{
  if (!iniciado_) {         // arranca con la medida absoluta del acelerómetro
    theta_ = angulo_acc;
    iniciado_ = true;
    return theta_;
  }
  const double alfa = tau_ / (tau_ + dt);
  theta_ = alfa * (theta_ + omega * dt) + (1.0 - alfa) * angulo_acc;
  return theta_;
}

double rms_error(const std::vector<double> & a, const std::vector<double> & b)
{
  if (a.size() != b.size() || a.empty()) {
    throw std::invalid_argument("rms_error: tamaños distintos o vacíos");
  }
  double suma = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {suma += (a[i] - b[i]) * (a[i] - b[i]);}
  return std::sqrt(suma / static_cast<double>(a.size()));
}

}  // namespace sensores
