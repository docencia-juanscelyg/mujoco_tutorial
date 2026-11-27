// Implementación de simulacion.hpp. Ver los comentarios de la cabecera.
#include "ex_0_4_hola_mujoco/simulacion.hpp"

// En Rolling la API es get_package_share_path (devuelve std::filesystem::path);
// get_package_share_directory ya no existe (ver docs/FAQ.md).
#include <ament_index_cpp/get_package_share_path.hpp>

#include <array>
#include <stdexcept>

namespace hola_mujoco
{

std::string ruta_modelo(const std::string & nombre_fichero)
{
  // Consulta el índice de ament: devuelve <prefijo>/share/ex_0_4_hola_mujoco,
  // tanto si el paquete está en el workspace como en /opt/ros.
  return (ament_index_cpp::get_package_share_path("ex_0_4_hola_mujoco") / "models" /
         nombre_fichero).string();
}

ModelPtr cargar_modelo(const std::string & ruta_xml)
{
  // mj_loadXML(fichero, VFS, búfer_error, tamaño_búfer):
  //  - VFS = nullptr → leer del disco.
  //  - Si falla devuelve nullptr y escribe el motivo en el búfer.
  std::array<char, 1000> error{};
  mjModel * m = mj_loadXML(ruta_xml.c_str(), nullptr, error.data(), error.size());
  if (!m) {
    throw std::runtime_error("No se pudo cargar '" + ruta_xml + "': " + error.data());
  }
  return ModelPtr(m);   // a partir de aquí, unique_ptr se encarga de liberarlo
}

std::string formatear_version(int v)
{
  // Desde MuJoCo 3.x el formato es MAYOR*1000000 + MENOR*1000 + PARCHE.
  return std::to_string(v / 1000000) + "." + std::to_string((v / 1000) % 1000) + "." +
         std::to_string(v % 1000);
}

// mj_version(): función de la librería → versión de lo que se carga en ejecución.
std::string version_mujoco_runtime() {return formatear_version(mj_version());}

// mjVERSION_HEADER: macro de mujoco.h → versión fijada al compilar.
std::string version_mujoco_cabeceras() {return formatear_version(mjVERSION_HEADER);}

}  // namespace hola_mujoco
