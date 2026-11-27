"""Tests unitarios: cada comprobación con datos controlados (ficheros falsos).

No dependen de la máquina: crean un /etc/os-release o un /opt/ros de mentira
en un directorio temporal (``tmp_path``, fixture de pytest).
"""
import comprobar_requisitos as c
from resultado import AVISO, FALLO, OK

PLAT = {"ubuntu": "26.04", "ubuntu_codename": "resolute", "ros_distro": "rolling"}


def _os_release(tmp_path, version, codigo):
    p = tmp_path / "os-release"
    p.write_text(f'ID=ubuntu\nPRETTY_NAME="Ubuntu {version}"\n'
                 f'VERSION_ID="{version}"\nVERSION_CODENAME={codigo}\n')
    return p


def test_leer_os_release_quita_comillas(tmp_path):
    datos = c.leer_os_release(_os_release(tmp_path, "26.04", "resolute"))
    assert datos["VERSION_ID"] == "26.04" and datos["VERSION_CODENAME"] == "resolute"


def test_ubuntu_correcto(tmp_path):
    r = c.comprobar_ubuntu(PLAT, _os_release(tmp_path, "26.04", "resolute"))
    assert r.estado in (OK, AVISO)


def test_ubuntu_incorrecto(tmp_path):
    r = c.comprobar_ubuntu(PLAT, _os_release(tmp_path, "24.04", "noble"))
    assert r.estado == FALLO and "26.04" in r.detalle


def test_ros(tmp_path):
    assert c.comprobar_ros(PLAT, tmp_path).estado == FALLO          # nada instalado
    (tmp_path / "jazzy").mkdir()
    (tmp_path / "jazzy" / "setup.bash").touch()
    r = c.comprobar_ros(PLAT, tmp_path)
    assert r.estado == FALLO and "jazzy" in r.detalle               # otra distro
    (tmp_path / "rolling" / "bin").mkdir(parents=True)
    (tmp_path / "rolling" / "setup.bash").touch()
    (tmp_path / "rolling" / "bin" / "ros2").touch()
    assert c.comprobar_ros(PLAT, tmp_path).estado == OK


def test_opengl_sin_pantalla_es_aviso():
    r = c.comprobar_opengl(entorno={})
    assert r.estado in (AVISO, FALLO)        # FALLO solo si no hay libGL


def test_cumple_version_egl():
    assert c.cumple_version_egl((1, 5))
    assert c.cumple_version_egl((1, 4))
    assert c.cumple_version_egl((2, 0))
    assert not c.cumple_version_egl((1, 3))
