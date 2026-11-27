from glob import glob

from setuptools import find_packages, setup

package_name = "ex_5_4_rosbag_analisis"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/models", glob("models/*.xml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Autor del tutorial",
    maintainer_email="autor@tutorial.invalid",
    description="Ejemplo 5.4: rosbag2 y análisis simulación frente a robot real (emulado).",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [
        "robot_emulado = ex_5_4_rosbag_analisis.robot_emulado:main",
        "analizar_bags = ex_5_4_rosbag_analisis.analizar_bags:main",
    ]},
)
