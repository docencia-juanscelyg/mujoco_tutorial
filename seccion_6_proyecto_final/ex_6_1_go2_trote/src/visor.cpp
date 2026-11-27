// Ejemplo 6.1 — Visor GLFW (ver visor.hpp). Sin ratón: la cámara sigue al cuerpo.
#include "ex_6_1_go2_trote/visor.hpp"

#ifdef CON_GLFW
#include <GLFW/glfw3.h>
#endif

namespace go2
{

struct Visor::Impl
{
#ifdef CON_GLFW
  GLFWwindow * ventana = nullptr;
  mjvCamera cam;
  mjvOption opt;
  mjvScene scn;
  mjrContext con;
#endif
};

Visor::Visor()
: impl_(std::make_unique<Impl>()) {}

Visor::~Visor()
{
#ifdef CON_GLFW
  if (impl_->ventana) {
    mjv_freeScene(&impl_->scn);
    mjr_freeContext(&impl_->con);
    glfwDestroyWindow(impl_->ventana);
  }
#endif
}

bool Visor::abrir(const mjModel * m, int cuerpo_seguido, const std::string & titulo)
{
#ifdef CON_GLFW
  if (!glfwInit()) {return false;}
  impl_->ventana = glfwCreateWindow(1000, 700, titulo.c_str(), nullptr, nullptr);
  if (!impl_->ventana) {return false;}
  glfwMakeContextCurrent(impl_->ventana);
  glfwSwapInterval(0);   // sin v-sync: el ritmo lo marca el bucle de simulación
  mjv_defaultCamera(&impl_->cam);
  mjv_defaultOption(&impl_->opt);
  mjv_defaultScene(&impl_->scn);
  mjr_defaultContext(&impl_->con);
  mjv_makeScene(m, &impl_->scn, 4000);
  mjr_makeContext(m, &impl_->con, mjFONTSCALE_150);
  // Cámara de seguimiento: mira siempre al cuerpo, desde detrás y a un lado.
  impl_->cam.type = mjCAMERA_TRACKING;
  impl_->cam.trackbodyid = cuerpo_seguido;
  impl_->cam.distance = 1.6;
  impl_->cam.azimuth = 135;
  impl_->cam.elevation = -20;
  return true;
#else
  (void)m;
  (void)cuerpo_seguido;
  (void)titulo;
  return false;
#endif
}

bool Visor::dibujar(const mjModel * m, mjData * d, const std::string & texto)
{
#ifdef CON_GLFW
  if (!impl_->ventana || glfwWindowShouldClose(impl_->ventana)) {return false;}
  mjrRect vista = {0, 0, 0, 0};
  glfwGetFramebufferSize(impl_->ventana, &vista.width, &vista.height);
  mjv_updateScene(m, d, &impl_->opt, nullptr, &impl_->cam, mjCAT_ALL, &impl_->scn);
  mjr_render(vista, &impl_->scn, &impl_->con);
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, vista, texto.c_str(), nullptr, &impl_->con);
  glfwSwapBuffers(impl_->ventana);
  glfwPollEvents();
  return true;
#else
  (void)m;
  (void)d;
  (void)texto;
  return false;
#endif
}

}  // namespace go2
