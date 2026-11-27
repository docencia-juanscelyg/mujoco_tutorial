"""Test de integración (SOLO LOCAL: necesita GPU/EGL).

``check --solo rendimiento`` debe producir en el informe:
  - "tiempo real" en OK con RTF ≥ 10;
  - "render EGL"  en OK con FPS ≥ 60.
"""
import re
import tempfile
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import launch_testing.util
import pytest

SALIDA = Path(tempfile.gettempdir()) / "test_tutorial_diag_rendimiento.md"


@pytest.mark.solo_local
@pytest.mark.launch_test
def generate_test_description():
    SALIDA.unlink(missing_ok=True)
    check = launch.actions.ExecuteProcess(
        cmd=["ros2", "run", "tutorial_diag", "check", "--solo", "rendimiento",
             "--salida", str(SALIDA)], name="check", output="screen")
    return launch.LaunchDescription([check, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()]), {"check": check}


class TestEspera(unittest.TestCase):

    def test_esperar(self, proc_info, check):
        proc_info.assertWaitForShutdown(process=check, timeout=120)


@launch_testing.post_shutdown_test()
class TestRendimiento(unittest.TestCase):

    def _fila(self, md, nombre):
        """Devuelve (estado, detalle) de la fila ``nombre`` de la tabla Markdown."""
        m = re.search(rf"^\| \S+ (\w+) \| {nombre} \| (.*) \|$", md, re.MULTILINE)
        self.assertIsNotNone(m, f"Falta la fila '{nombre}' en el informe:\n{md}")
        return m.group(1), m.group(2)

    def test_rendimiento(self):
        md = SALIDA.read_text()
        estado, detalle = self._fila(md, "tiempo real")
        rtf = float(re.search(r"RTF=([\d.]+)", detalle).group(1))
        self.assertGreaterEqual(rtf, 10.0, f"RTF={rtf} < 10")
        self.assertEqual(estado, "OK")
        estado, detalle = self._fila(md, "render EGL")
        fps = float(re.search(r"FPS=([\d.]+)", detalle).group(1))
        self.assertGreaterEqual(fps, 60.0, f"FPS={fps} < 60")
        self.assertEqual(estado, "OK")
