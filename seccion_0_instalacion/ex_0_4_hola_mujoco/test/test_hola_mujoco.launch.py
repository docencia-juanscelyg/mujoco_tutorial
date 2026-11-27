"""Test de integración: ejecuta ``hola_mujoco`` y comprueba su salida.

CMake pasa la ruta del binario compilado en la variable HOLA_MUJOCO_BIN.
Comprobaciones (después de que termine el proceso):
  - código de salida 0;
  - las tres versiones impresas son iguales;
  - última línea "Hola MuJoCo: 1000 pasos, t_final=1.000 s".
"""
import os
import re
import unittest

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.util
import pytest

BINARIO = os.environ.get("HOLA_MUJOCO_BIN", "")


@pytest.mark.launch_test
def generate_test_description():
    proceso = launch.actions.ExecuteProcess(cmd=[BINARIO], name="hola_mujoco", output="screen")
    # KeepAliveProc mantiene vivo el launch hasta que acaben los tests activos.
    return launch.LaunchDescription([proceso, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()]), {
        "proceso": proceso}


class TestEsperaFin(unittest.TestCase):
    """Test activo: espera a que el binario termine (sin él, launch_testing lo mataría)."""

    def test_esperar_fin(self, proc_info, proceso):
        proc_info.assertWaitForShutdown(process=proceso, timeout=30)


@launch_testing.post_shutdown_test()
class TestSalida(unittest.TestCase):

    def test_salida(self, proc_output, proc_info, proceso):
        texto = "".join(o.text.decode() for o in proc_output[proceso])
        self.assertEqual(proc_info[proceso].returncode, 0, texto)
        versiones = re.findall(r"^(?:MuJoCo cabeceras|MuJoCo librería|versions.yaml)\s*: (\S+)",
                               texto, re.MULTILINE)
        self.assertEqual(len(versiones), 3, texto)
        self.assertEqual(len(set(versiones)), 1, f"versiones distintas: {versiones}")
        self.assertIn("Hola MuJoCo: 1000 pasos, t_final=1.000 s", texto)
