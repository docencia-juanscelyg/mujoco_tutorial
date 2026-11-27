"""Test de integración: ejecuta ``periodo_pendulo`` y comprueba su tabla.

Para cada amplitud por defecto (5°, 30°, 90°, 150°) el error relativo frente
a la teoría exacta debe ser menor que 1e-6.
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

BINARIO = os.environ.get("PERIODO_PENDULO_BIN", "")


@pytest.mark.launch_test
def generate_test_description():
    proceso = launch.actions.ExecuteProcess(cmd=[BINARIO], name="periodo", output="screen")
    return launch.LaunchDescription([proceso, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()]), {
        "proceso": proceso}


class TestEsperaFin(unittest.TestCase):

    def test_esperar_fin(self, proc_info, proceso):
        proc_info.assertWaitForShutdown(process=proceso, timeout=30)


@launch_testing.post_shutdown_test()
class TestTabla(unittest.TestCase):

    def test_tabla(self, proc_output, proc_info, proceso):
        texto = "".join(o.text.decode() for o in proc_output[proceso])
        self.assertEqual(proc_info[proceso].returncode, 0, texto)
        filas = re.findall(r"^\s*(\d+\.\d)\s+[\d.]+\s+[\d.]+\s+([\d.e+-]+)", texto, re.M)
        self.assertEqual([f[0] for f in filas], ["5.0", "30.0", "90.0", "150.0"], texto)
        for grados, error in filas:
            self.assertLess(float(error), 1e-6, f"θ₀={grados}°")
