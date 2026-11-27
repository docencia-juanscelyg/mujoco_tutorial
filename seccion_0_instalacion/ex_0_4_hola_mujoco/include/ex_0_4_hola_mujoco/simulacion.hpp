// =============================================================================
// simulacion.hpp — utilidades mínimas para cargar y simular MuJoCo desde C++.
//
// MuJoCo es una API C: crea objetos con mj_loadXML / mj_makeData y hay que
// liberarlos con mj_deleteModel / mj_deleteData. Aquí los envolvemos en
// std::unique_ptr para que se liberen solos (RAII), incluso si hay excepciones.
// =============================================================================
#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>

namespace hola_mujoco
{

// "Deleters": le dicen a unique_ptr qué función C llamar al destruir el puntero.
struct ModelDeleter { void operator()(mjModel * m) const {mj_deleteModel(m);} };
struct DataDeleter { void operator()(mjData * d) const {mj_deleteData(d);} };

// ModelPtr m = cargar_modelo(...);   →  m.get() da el mjModel* para la API C.
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, DataDeleter>;

// Ruta absoluta a un modelo instalado en share/ex_0_4_hola_mujoco/models/.
std::string ruta_modelo(const std::string & nombre_fichero);

// Carga un MJCF. Lanza std::runtime_error con el mensaje de MuJoCo si falla.
ModelPtr cargar_modelo(const std::string & ruta_xml);

// Versión de la librería ENLAZADA (en ejecución, mj_version()), p. ej. "3.12.0".
std::string version_mujoco_runtime();

// Versión de las cabeceras con las que se COMPILÓ (mjVERSION_HEADER).
std::string version_mujoco_cabeceras();

// Convierte el entero de MuJoCo (3012000) a texto ("3.12.0").
std::string formatear_version(int version_entera);

}  // namespace hola_mujoco
