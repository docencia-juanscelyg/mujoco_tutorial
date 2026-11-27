from glob import glob

from setuptools import find_packages, setup

package_name = "tutorial_diag"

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
    description="Ejemplo 0.6: diagnóstico de la sección 0 con informe Markdown.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            # ros2 run tutorial_diag check
            "check = tutorial_diag.check:main",
        ],
    },
)
