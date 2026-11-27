// Tests de la simulación completa: criterios numéricos sobre los errores RMS.
#include <gtest/gtest.h>

#include <cmath>

#include "ex_0_4_hola_mujoco/simulacion.hpp"
#include "ex_1_3_actuadores_sensores/simulacion.hpp"

using namespace sensores;

namespace
{

Resultados con(Actuador a, unsigned semilla = 1)
{
  Opciones op;
  op.actuador = a;
  op.semilla = semilla;
  return simular(op);
}

}  // namespace

TEST(Simulacion, SeleccionarActuadorDesactivaLosDemasGrupos)
{
  auto m = hola_mujoco::cargar_modelo(ruta_modelo());
  seleccionar_actuador(m.get(), Actuador::Posicion);
  EXPECT_EQ(m->opt.disableactuator, 0b101);   // grupos 0 y 2 desactivados
  seleccionar_actuador(m.get(), Actuador::Motor);
  EXPECT_EQ(m->opt.disableactuator, 0b110);
}

TEST(Simulacion, EncoderTieneRuidoDeCuantizacionTeorico)
{
  // Error uniforme en ±media cuenta → RMS = resolución/√12.
  const double teorico = (2.0 * M_PI / 1024) / std::sqrt(12.0);
  EXPECT_NEAR(con(Actuador::Motor).encoder, teorico, 0.1 * teorico);
}

TEST(Simulacion, ComplementarioMejoraAcelerometroYGiroscopio)
{
  const Resultados r = con(Actuador::Motor);
  EXPECT_LT(r.complementario, r.acelerometro / 5.0);
  EXPECT_LT(r.complementario, r.giroscopio / 20.0);   // el giroscopio integrado deriva
}

TEST(Simulacion, TauDelComplementarioTieneUnOptimo)
{
  auto con_tau = [](double tau) {
      Opciones op;
      op.tau_complementario = tau;
      return simular(op).complementario;
    };
  const double optimo = con_tau(0.1);
  EXPECT_LT(optimo, con_tau(2.0));    // τ grande: domina el sesgo del giroscopio
  EXPECT_LT(optimo, con_tau(0.005));  // τ pequeño: domina el ruido del acelerómetro
}

TEST(Simulacion, VelocidadFiltradaMejoraLaDerivadaDelEncoder)
{
  const Resultados r = con(Actuador::Motor);
  EXPECT_LT(r.vel_filtrada, r.vel_derivada / 10.0);
}

TEST(Simulacion, SeguimientoSegunActuador)
{
  const double motor = con(Actuador::Motor).seguimiento;
  const double velocidad = con(Actuador::Velocidad).seguimiento;
  const double posicion = con(Actuador::Posicion).seguimiento;
  EXPECT_LT(motor, 0.01);       // PD + compensación de gravedad
  EXPECT_LT(velocidad, 0.03);   // servo de velocidad + lazo de posición externo
  EXPECT_LT(posicion, 0.15);    // servo de posición sin compensar la gravedad...
  EXPECT_GT(posicion, motor);   // ...sigue peor que el motor bien controlado
}

TEST(Simulacion, MismaSemillaMismoResultado)
{
  EXPECT_DOUBLE_EQ(con(Actuador::Motor, 7).acelerometro, con(Actuador::Motor, 7).acelerometro);
  EXPECT_NE(con(Actuador::Motor, 7).acelerometro, con(Actuador::Motor, 8).acelerometro);
}
