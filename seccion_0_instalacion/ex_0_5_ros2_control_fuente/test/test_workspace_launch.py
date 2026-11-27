"""Test de integración: el workspace tiene mujoco_ros2_control compilado desde fuente.

Lee el estado real del workspace (requiere haber ejecutado ``compilar_fuente``
y los tests de src/Thirdparty):
  1. ``ros2 pkg prefix mujoco_ros2_control`` apunta a <ws>/install (overlay),
     no a /opt/ros.
  2. Está compilado en Release (CMAKE_BUILD_TYPE en CMakeCache.txt).
  3. Hay resultados de tests de mujoco_ros2_control: > 0 tests, 0 fallos y 0 errores.
  4. ``tests_fuente --sin-ejecutar`` imprime "OK tests=<N> fallos=0" y sale con 0.

3 y 4 dependen de la máquina (los tests de terceros miden tiempos y renderizan):
sin GPU (``TUTORIAL_SOLO_HEADLESS=1``, como en el CI) se omiten.
"""
import os
import re
import subprocess
import sys
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import launch_testing.util
import pytest

from ex_0_5_ros2_control_fuente.espacio_trabajo import ruta_ws

WS = ruta_ws()
SIN_GPU = os.environ.get("TUTORIAL_SOLO_HEADLESS") == "1"
PISTA = "Ejecuta 'ros2 run ex_0_5_ros2_control_fuente compilar_fuente' (ver README)."


@pytest.mark.launch_test
def generate_test_description():
    # Sin procesos propios: KeepAliveProc mantiene el launch vivo durante los tests.
    return launch.LaunchDescription([launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()])


class TestWorkspace(unittest.TestCase):

    def test_1_overlay(self):
        # colcon test solo carga las dependencias de ESTE paquete: cargamos el
        # overlay completo del workspace para preguntar como lo haría un usuario.
        r = subprocess.run(["bash", "-c", f"source '{WS}/install/setup.bash' && "
                            "ros2 pkg prefix mujoco_ros2_control"],
                           capture_output=True, text=True)
        prefijo = Path(r.stdout.strip())
        self.assertTrue(str(prefijo).startswith(str(WS / "install")),
                        f"mujoco_ros2_control se toma de '{prefijo}', no del workspace {WS}. "
                        + PISTA)

    def test_2_release(self):
        cache = WS / "build" / "mujoco_ros2_control" / "CMakeCache.txt"
        self.assertTrue(cache.exists(), f"no existe {cache}. " + PISTA)
        m = re.search(r"^CMAKE_BUILD_TYPE:STRING=(.*)$", cache.read_text(), re.MULTILINE)
        self.assertEqual(m.group(1) if m else "", "Release")

    @unittest.skipIf(SIN_GPU, "solo local: resultados de terceros dependen de la máquina")
    def test_3_resultados(self):
        base = WS / "build" / "mujoco_ros2_control"
        r = subprocess.run([sys.executable, "-m", "colcon", "test-result",
                            "--test-result-base", str(base)],
                           capture_output=True, text=True, cwd=WS)
        m = re.search(r"Summary: (\d+) tests?, (\d+) errors?, (\d+) failures?", r.stdout)
        self.assertIsNotNone(m, "no hay resultados: ejecuta "
                                "'ros2 run ex_0_5_ros2_control_fuente tests_fuente'")
        n, e, f = map(int, m.groups())
        self.assertGreater(n, 0)
        self.assertEqual((e, f), (0, 0), f"{f} fallos y {e} errores")

    @unittest.skipIf(SIN_GPU, "solo local: resultados de terceros dependen de la máquina")
    def test_4_script(self):
        r = subprocess.run(["ros2", "run", "ex_0_5_ros2_control_fuente", "tests_fuente",
                            "--sin-ejecutar"], capture_output=True, text=True,
                           env={**os.environ, "TUTORIAL_WS": str(WS)}, timeout=120)
        self.assertRegex(r.stdout, r"(?m)^OK tests=\d+ fallos=0",
                         f"salida: {r.stdout.strip()} {r.stderr.strip()[-200:]}")
        self.assertEqual(r.returncode, 0)
