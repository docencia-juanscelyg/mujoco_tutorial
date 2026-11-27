"""Test de integración: ejecuta ``comparar_jacobianos`` y comprueba los errores.

- MuJoCo vs numérico < 1e-6 y MuJoCo vs analítico < 1e-12 (traslación y rotación).
- La manipulabilidad con el codo estirado (q3 = 0) es ≈ 0.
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

BINARIO = os.environ.get("COMPARAR_JACOBIANOS_BIN", "")


@pytest.mark.launch_test
def generate_test_description():
    proceso = launch.actions.ExecuteProcess(cmd=[BINARIO, "300"], name="jac", output="screen")
    return launch.LaunchDescription([proceso, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()]), {"proceso": proceso}


class TestEspera(unittest.TestCase):

    def test_esperar(self, proc_info, proceso):
        proc_info.assertWaitForShutdown(process=proceso, timeout=30)


@launch_testing.post_shutdown_test()
class TestSalida(unittest.TestCase):

    def test_salida(self, proc_output, proc_info, proceso):
        texto = "".join(o.text.decode() for o in proc_output[proceso])
        self.assertEqual(proc_info[proceso].returncode, 0, texto)
        num = re.search(r"vs numérico\s+traslación=(\S+)\s+rotación=(\S+)", texto)
        ana = re.search(r"vs analítico\s+traslación=(\S+)\s+rotación=(\S+)", texto)
        self.assertLess(max(map(float, num.groups())), 1e-6)
        self.assertLess(max(map(float, ana.groups())), 1e-12)
        w = float(re.search(r"q3=0\.00\s+w=([\d.]+)", texto).group(1))
        self.assertLess(w, 1e-4)
