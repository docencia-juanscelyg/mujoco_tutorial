"""Test de integración: ``seguir_circulo_dls`` sigue el círculo con error < 5 mm."""
import os
import re
import unittest

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.util
import pytest

BINARIO = os.environ.get("SEGUIR_CIRCULO_DLS_BIN", "")


@pytest.mark.launch_test
def generate_test_description():
    proceso = launch.actions.ExecuteProcess(cmd=[BINARIO], name="dls", output="screen")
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
        error = float(re.search(r"error máximo=([\d.e+-]+) mm", texto).group(1))
        self.assertLess(error, 5.0)
        pasos = dict(re.findall(r"λ=([\d.]+)\s+‖Δq‖=([\d.]+)", texto))
        self.assertGreater(float(pasos["0.00"]), 10 * float(pasos["0.05"]))
