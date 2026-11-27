// =============================================================================
// Ejemplo 1.1 (C++) — Visor interactivo con GLFW, en tiempo real.
//
// Adaptado de sample/basic.cc de MuJoCo (Copyright 2021 DeepMind Technologies
// Limited, licencia Apache 2.0), instalado en
// /opt/ros/rolling/opt/mujoco_vendor/sample/basic.cc.
//
// Piezas de la visualización de MuJoCo:
//   mjvCamera  cámara abstracta (posición, distancia, ángulos)
//   mjvOption  qué se dibuja (sitios, ejes, contactos...)
//   mjvScene   lista de geometrías a dibujar, generada desde mjData
//   mjrContext recursos de OpenGL (texturas, fuentes, buffers)
// En cada fotograma: mjv_updateScene (estado → escena) y mjr_render (escena → píxeles).
//
// Ratón: botón izquierdo = rotar, derecho = desplazar, rueda = zoom.
// Teclado: Retroceso = reiniciar.
//
// Uso:
//   ros2 run ex_1_1_bucle_simulacion visor_pendulo           # suelta a 60°
//   ros2 run ex_1_1_bucle_simulacion visor_pendulo 120
// =============================================================================
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "ex_1_1_bucle_simulacion/pendulo.hpp"

namespace
{

// GLFW llama a funciones C sin contexto: el estado del visor vive en globales
// de este fichero (igual que en basic.cc).
mjModel * m = nullptr;
mjData * d = nullptr;
mjvCamera cam;
mjvOption opt;
mjvScene scn;
mjrContext con;
double theta0 = M_PI / 3.0;

bool boton_izq = false, boton_med = false, boton_der = false;
double ultimo_x = 0.0, ultimo_y = 0.0;

void reiniciar()
{
  mj_resetData(m, d);
  d->qpos[0] = theta0;
  mj_forward(m, d);
}

void teclado(GLFWwindow *, int key, int, int act, int)
{
  if (act == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {reiniciar();}
}

void boton_raton(GLFWwindow * ventana, int, int, int)
{
  boton_izq = glfwGetMouseButton(ventana, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  boton_med = glfwGetMouseButton(ventana, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
  boton_der = glfwGetMouseButton(ventana, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
  glfwGetCursorPos(ventana, &ultimo_x, &ultimo_y);
}

void mover_raton(GLFWwindow * ventana, double x, double y)
{
  if (!boton_izq && !boton_med && !boton_der) {return;}
  const double dx = x - ultimo_x, dy = y - ultimo_y;
  ultimo_x = x;
  ultimo_y = y;
  int ancho, alto;
  glfwGetWindowSize(ventana, &ancho, &alto);
  const bool shift = glfwGetKey(ventana, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
    glfwGetKey(ventana, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
  mjtMouse accion;
  if (boton_der) {
    accion = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  } else if (boton_izq) {
    accion = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  } else {
    accion = mjMOUSE_ZOOM;
  }
  // Desplazamientos normalizados por la altura de la ventana.
  mjv_moveCamera(m, accion, dx / alto, dy / alto, &cam);
}

void rueda(GLFWwindow *, double, double dy)
{
  mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * dy, &cam);
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 1) {theta0 = std::atof(argv[1]) * M_PI / 180.0;}

  pendulo::ModelPtr modelo = hola_mujoco::cargar_modelo(pendulo::ruta_modelo());
  pendulo::DataPtr datos(mj_makeData(modelo.get()));
  m = modelo.get();
  d = datos.get();
  reiniciar();

  // --- Ventana y contexto OpenGL ---------------------------------------------
  if (!glfwInit()) {
    std::fprintf(stderr, "ERROR: no se pudo iniciar GLFW (¿hay pantalla?)\n");
    return 1;
  }
  GLFWwindow * ventana = glfwCreateWindow(1200, 900, "Péndulo — ejemplo 1.1", nullptr, nullptr);
  if (!ventana) {
    std::fprintf(stderr, "ERROR: no se pudo crear la ventana\n");
    return 1;
  }
  glfwMakeContextCurrent(ventana);
  glfwSwapInterval(1);   // v-sync: glfwSwapBuffers espera al refresco del monitor

  // --- Estructuras de visualización de MuJoCo ---------------------------------
  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);
  mjv_makeScene(m, &scn, 2000);              // hasta 2000 geometrías
  mjr_makeContext(m, &con, mjFONTSCALE_150);  // necesita el contexto OpenGL actual

  glfwSetKeyCallback(ventana, teclado);
  glfwSetCursorPosCallback(ventana, mover_raton);
  glfwSetMouseButtonCallback(ventana, boton_raton);
  glfwSetScrollCallback(ventana, rueda);

  // --- Bucle principal: física en tiempo real y dibujo a ~60 Hz ----------------
  // Sincronizamos el tiempo simulado con el reloj de pared: se simula hasta
  // alcanzar el tiempo de reloj transcurrido y luego se dibuja.
  using Reloj = std::chrono::steady_clock;
  auto inicio = Reloj::now();
  double t_sim_inicio = d->time;
  while (!glfwWindowShouldClose(ventana)) {
    const double reloj = std::chrono::duration<double>(Reloj::now() - inicio).count();
    if (d->time < t_sim_inicio) {   // se ha pulsado Retroceso: reiniciar el reloj
      inicio = Reloj::now();
      t_sim_inicio = d->time;
    }
    while (d->time - t_sim_inicio < reloj) {
      mj_step(m, d);
    }

    mjrRect ventana_px = {0, 0, 0, 0};
    glfwGetFramebufferSize(ventana, &ventana_px.width, &ventana_px.height);
    mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);
    mjr_render(ventana_px, &scn, &con);

    char texto[64];
    std::snprintf(texto, sizeof(texto), "t = %.2f s   θ = %+.1f°", d->time,
      d->qpos[0] * 180.0 / M_PI);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, ventana_px, texto, nullptr, &con);

    glfwSwapBuffers(ventana);
    glfwPollEvents();
  }

  mjv_freeScene(&scn);
  mjr_freeContext(&con);
  // glfwTerminate() se omite, como en basic.cc: falla con algunos drivers NVIDIA de Linux.
  return 0;
}
