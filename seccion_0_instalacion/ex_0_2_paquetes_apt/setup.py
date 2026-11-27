from glob import glob

from setuptools import find_packages, setup

package_name = "ex_0_2_paquetes_apt"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Autor del tutorial",
    maintainer_email="autor@tutorial.invalid",
    description="Ejemplo 0.2: demos de mujoco_ros2_control por apt.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "mover_brazo = ex_0_2_paquetes_apt.mover_brazo:main",
            "verificar_joint_states = ex_0_2_paquetes_apt.verificar_joint_states:main",
        ],
    },
)
