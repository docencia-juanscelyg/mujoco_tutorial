from glob import glob

from setuptools import find_packages, setup

package_name = "ex_5_3_turtlebot_easynav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        # Reutilización del ejemplo 1.5: se instala su generador de escenas tal cual.
        ("share/" + package_name + "/escena",
         ["../../seccion_1_fundamentos/ex_1_5_mjspec/generador_escenas.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Autor del tutorial",
    maintainer_email="autor@tutorial.invalid",
    description="Ejemplo 5.3: TurtleBot3 en MuJoCo navegando con EasyNav.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [
        "simulador_tb3 = ex_5_3_turtlebot_easynav.simulador_tb3:main",
        "navegar_waypoints = ex_5_3_turtlebot_easynav.navegar_waypoints:main",
    ]},
)
