"""Test de integración: ejecuta ``simular_sensores`` y comprueba su tabla.

- Termina con código 0 e imprime las ocho filas RMS.
- El filtro complementario es al menos 5 veces mejor que el acelerómetro solo.
- La velocidad filtrada es al menos 10 veces mejor que la derivada del encoder.
- El seguimiento con el motor tiene error RMS < 0.01 rad.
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

BINARIO = os.environ.get("SIMULAR_SENSORES_BIN", "")


@pytest.mark.launch_test
def generate_test_description():
    proceso = launch.actions.ExecuteProcess(cmd=[BINARIO, "--actuador", "motor"],
                                            name="simular_sensores", output="screen")
    return launch.LaunchDescription([proceso, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()]), {"proceso": proceso}


class TestEspera(unittest.TestCase):

    def test_esperar(self, proc_info, proceso):
        proc_info.assertWaitForShutdown(process=proceso, timeout=30)


@launch_testing.post_shutdown_test()
class TestTabla(unittest.TestCase):

    def test_tabla(self, proc_output, proc_info, proceso):
        texto = "".join(o.text.decode() for o in proc_output[proceso])
        self.assertEqual(proc_info[proceso].returncode, 0, texto)
        rms = {k: float(v) for k, v in re.findall(r"^(\w+)\s+RMS=([\d.]+)", texto, re.M)}
        self.assertEqual(len(rms), 8, texto)
        self.assertLess(rms["complementario"], rms["acelerometro"] / 5)
        self.assertLess(rms["vel_filtrada"], rms["vel_derivada"] / 10)
        self.assertLess(rms["seguimiento"], 0.01)
