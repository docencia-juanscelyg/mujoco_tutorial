// Tests unitarios de la librería: versiones y carga de modelos.
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "ex_0_4_hola_mujoco/simulacion.hpp"

using namespace hola_mujoco;

TEST(Simulacion, FormatearVersion)
{
  EXPECT_EQ(formatear_version(3012000), "3.12.0");
  EXPECT_EQ(formatear_version(3002007), "3.2.7");
}

TEST(Simulacion, LibreriaEnlazadaEsLaDeVersionsYaml)
{
  // Falla si se ha enlazado otro MuJoCo distinto del de mujoco_vendor.
  EXPECT_EQ(version_mujoco_runtime(), version_mujoco_cabeceras());
  EXPECT_EQ(version_mujoco_runtime(), std::string(TUTORIAL_MUJOCO_C_VERSION));
}

TEST(Simulacion, CargaPendulo)
{
  ModelPtr m = cargar_modelo(ruta_modelo("pendulo.xml"));
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->nq, 1);
  EXPECT_DOUBLE_EQ(m->opt.timestep, 0.001);
}

TEST(Simulacion, ModeloInexistenteLanzaExcepcion)
{
  EXPECT_THROW(cargar_modelo("/no/existe.xml"), std::runtime_error);
}
