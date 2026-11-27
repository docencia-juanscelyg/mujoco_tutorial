"""Configuración común de pytest para los tests de este paquete.

Define el marcador ``solo_local`` para los tests que necesitan GPU/EGL real
(GPU real o render de cámara). Se omiten si existe la variable TUTORIAL_SOLO_HEADLESS=1,
por ejemplo en una máquina de integración continua sin GPU.
"""
import os

import pytest


def pytest_configure(config):
    # Registrar el marcador evita el aviso "Unknown pytest.mark.solo_local".
    config.addinivalue_line("markers", "solo_local: necesita GPU/EGL (GPU real o render de cámara)")


def pytest_collection_modifyitems(config, items):
    if os.environ.get("TUTORIAL_SOLO_HEADLESS") == "1":
        saltar = pytest.mark.skip(reason="solo local: TUTORIAL_SOLO_HEADLESS=1")
        for item in items:
            if "solo_local" in item.keywords:
                item.add_marker(saltar)
