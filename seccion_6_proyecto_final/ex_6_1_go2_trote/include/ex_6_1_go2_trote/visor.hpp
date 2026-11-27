// Ejemplo 6.1 — Visor GLFW opcional con cámara que sigue al robot.
//
// Adaptado de sample/basic.cc de MuJoCo (Copyright 2021 DeepMind Technologies
// Limited, Apache 2.0), como el visor del ejemplo 1.1. Si el paquete se compila
// sin GLFW, abrir() devuelve false y el nodo sigue sin ventana.
#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>

namespace go2
{

class Visor
{
public:
  Visor();
  ~Visor();
  // Crea la ventana y el contexto OpenGL en el hilo que llama (el de la simulación).
  bool abrir(const mjModel * m, int cuerpo_seguido, const std::string & titulo);
  // Dibuja el estado actual y un texto; false si el usuario ha cerrado la ventana.
  bool dibujar(const mjModel * m, mjData * d, const std::string & texto);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace go2
