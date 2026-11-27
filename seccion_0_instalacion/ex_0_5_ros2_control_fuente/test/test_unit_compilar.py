"""Tests unitarios de ``compilar_fuente`` y ``espacio_trabajo`` (no clonan nada)."""
from ex_0_5_ros2_control_fuente import compilar_fuente as c
from ex_0_5_ros2_control_fuente.espacio_trabajo import nombre_repo

REPO = "https://github.com/ros-controls/mujoco_ros2_control.git"


def test_nombre_repo():
    assert nombre_repo(REPO) == "mujoco_ros2_control"


def test_ordenes_clona_si_no_existe(tmp_path):
    cmds = c.ordenes(tmp_path, REPO, "0.1.4", python="python")
    assert cmds[0][:2] == ["git", "clone"] and "0.1.4" in cmds[0]
    assert "-DCMAKE_BUILD_TYPE=Release" in cmds[-1]


def test_ordenes_no_clona_si_existe(tmp_path):
    (tmp_path / "src" / "Thirdparty" / "mujoco_ros2_control").mkdir(parents=True)
    cmds = c.ordenes(tmp_path, REPO, "0.1.4", python="python")
    assert len(cmds) == 1 and cmds[0][1:4] == ["-m", "colcon", "build"]
