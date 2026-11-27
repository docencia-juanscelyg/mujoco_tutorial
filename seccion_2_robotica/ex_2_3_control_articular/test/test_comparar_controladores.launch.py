"""Test de integración: ``comparar_controladores`` imprime la tabla esperada.

- PD: no se establece (error estacionario por la gravedad).
- PD+gravedad y par calculado: error final < 1e-3 rad.
- Par calculado: establecimiento ≈ 5.83/ωn en las dos joints.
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

BINARIO = os.environ.get("COMPARAR_CONTROLADORES_BIN", "")


@pytest.mark.launch_test
def generate_test_description():
    proceso = launch.actions.ExecuteProcess(cmd=[BINARIO], name="control", output="screen")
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
        filas = {nombre.strip(): resto.split() for nombre, resto in
                 re.findall(r"^(PD\+gravedad|PD|par calculado)\s+(.*)$", texto, re.M)}
        self.assertEqual(filas["PD"][3], "nunca")
        for nombre in ("PD+gravedad", "par calculado"):
            self.assertLess(float(filas[nombre][6]), 1e-3)
            self.assertLess(float(filas[nombre][8]), 1e-3)
        pc = filas["par calculado"]
        self.assertAlmostEqual(float(pc[3]), 0.583, delta=0.02)
        self.assertAlmostEqual(float(pc[5]), 0.583, delta=0.02)
