"""Tests del control en espacio operacional contra la pared."""
import re
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

import empujar_pared as e


def test_lambda_es_la_masa_aparente():
    # Λ⁻¹ = J M⁻¹ Jᵀ: aplicar F = Λ·a en el efector produce la aceleración a.
    modelo = e.cargar()
    datos = mujoco.MjData(modelo)
    mujoco.mj_resetDataKeyframe(modelo, datos, 0)
    mujoco.mj_forward(modelo, datos)
    jacp = np.zeros((3, modelo.nv))
    mujoco.mj_jacSite(modelo, datos, jacp, None, modelo.site("efector").id)
    J = jacp[[0, 2], :]
    M = np.zeros((modelo.nv, modelo.nv))
    mujoco.mj_fullM(modelo, datos, M)
    lam = np.linalg.inv(J @ np.linalg.inv(M) @ J.T)
    a = np.array([0.3, -0.2])
    qdd = np.linalg.solve(M, J.T @ (lam @ a))
    assert J @ qdd == pytest.approx(a)


def test_friccion_activa_condim():
    assert e.cargar().geom("punta").condim == 1
    m = e.cargar(0.2)
    assert m.geom("punta").condim == 3 and m.geom_friction[m.geom("punta").id][0] == 0.2


def test_sin_friccion_fuerza_y_posicion():
    r = e.simular()
    assert abs(r["fuerza_media"] - 10.0) < 0.5           # ±5 %
    assert r["fuerza_std"] < 0.1
    assert r["error_z_max"] < 1e-3                        # < 1 mm siguiendo la senoide


def test_con_friccion_aparece_stick_slip_y_la_compensacion_mejora_z():
    sin = e.simular(friccion=0.1)
    con = e.simular(friccion=0.1, compensar=True)
    assert abs(sin["fuerza_media"] - 10.0) < 0.5          # la media se mantiene...
    assert sin["fuerza_std"] > 1.0                         # ...pero la fuerza vibra
    assert con["error_z_max"] < sin["error_z_max"] / 3     # compensar μ·N mejora Z


def test_script():
    r = subprocess.run([sys.executable, str(Path(e.__file__))], capture_output=True, text=True,
                       timeout=120)
    assert r.returncode == 0, r.stderr
    assert abs(float(re.search(r"media=([\d.]+) N", r.stdout).group(1)) - 10) < 0.5
