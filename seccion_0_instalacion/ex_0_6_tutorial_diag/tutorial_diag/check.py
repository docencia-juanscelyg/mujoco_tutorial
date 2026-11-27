"""Ejemplo 0.6 — ``ros2 run tutorial_diag check``: diagnóstico de la sección 0.

Ejecuta todas las comprobaciones de la sección 0, las muestra en la terminal y
escribe un informe Markdown (``informe_diag_<equipo>_<fecha>.md``).

Uso:
    ros2 run tutorial_diag check                       # todo (≈ 1 min)
    ros2 run tutorial_diag check --rapido              # sin arrancar la simulación ROS
    ros2 run tutorial_diag check --solo rendimiento    # solo una sección (repetible)
    ros2 run tutorial_diag check --salida informe.md
    ros2 run tutorial_diag check --ci                  # CI: rendimiento bajo = AVISO

Código de salida: 0 si no hay ningún FALLO, 1 en otro caso.
"""
import os

# MuJoCo elige el backend de OpenGL al importarse por primera vez. Fijamos EGL
# (render sin ventana) ANTES de cualquier `import mujoco`, aunque sea indirecto.
os.environ.setdefault("MUJOCO_GL", "egl")

import argparse  # noqa: E402
import platform  # noqa: E402
import sys  # noqa: E402
from datetime import datetime  # noqa: E402
from pathlib import Path  # noqa: E402

from tutorial_diag import comprobaciones as c  # noqa: E402
from tutorial_diag.informe import generar_markdown, resumen  # noqa: E402
from tutorial_diag.resultado import FALLO, Resultado  # noqa: E402

# Nombre corto de cada sección, en el orden en que se ejecutan.
SECCIONES = ["sistema", "apt", "python", "mujoco", "workspace", "tests", "ros",
             "rendimiento"]


def ruta_ws() -> Path:
    """Raíz del workspace: TUTORIAL_WS o, si no existe, <ws>/install/tutorial_diag/../.."""
    if os.environ.get("TUTORIAL_WS"):
        return Path(os.environ["TUTORIAL_WS"]).resolve()
    from ament_index_python.packages import get_package_prefix
    return Path(get_package_prefix("tutorial_diag")).resolve().parents[1]


def raiz_tutorial(ws: Path) -> Path:
    """Repositorio del tutorial, donde están los ejemplos Python sin colcon."""
    return Path(os.environ.get("TUTORIAL_REPO", ws / "src" / "mujoco_tutorial"))


def rendimiento(estricto: bool = True) -> list[Resultado]:
    # Import diferido: carga mujoco y Menagerie solo si se pide esta sección.
    from tutorial_diag.rendimiento import comprobar_rendimiento
    return comprobar_rendimiento(estricto)


def ejecutar(secciones: list[str], ws: Path, ci: bool = False) -> list[Resultado]:
    """Ejecuta las secciones pedidas y devuelve todos los resultados juntos."""
    from tutorial_versions import cargar
    v = cargar()
    # Tabla nombre → función. Las lambdas retrasan la ejecución hasta el bucle.
    tabla = {
        "sistema": lambda: c.sistema(v) + c.herramientas(),
        "apt": lambda: c.paquetes_apt(v),
        "python": lambda: c.entorno_python(v),
        "mujoco": lambda: c.mujoco_versiones(v) + c.render_offscreen(),
        "workspace": lambda: c.workspace(ws),
        "tests": lambda: c.tests_python(raiz_tutorial(ws)) + c.tests_colcon(ws),
        "ros": lambda: c.simulacion_headless(),
        "rendimiento": lambda: rendimiento(estricto=not ci),
    }
    resultados = []
    for s in secciones:
        print(f"· {s} ...", flush=True)
        try:
            resultados += tabla[s]()
        except Exception as e:  # el diagnóstico nunca debe romperse: se anota y sigue
            resultados.append(Resultado(s, "error interno", FALLO, f"{type(e).__name__}: {e}"))
    return resultados


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Diagnóstico del tutorial (sección 0)")
    parser.add_argument("--rapido", action="store_true", help="omitir la simulación ROS")
    parser.add_argument("--solo", choices=SECCIONES, action="append",
                        help="ejecutar solo esta sección (se puede repetir)")
    parser.add_argument("--ci", action="store_true",
                        help="integración continua: sin GPU, el rendimiento bajo es AVISO")
    parser.add_argument("--salida", type=Path, default=None, help="fichero del informe")
    args = parser.parse_args(argv)

    secciones = args.solo or [s for s in SECCIONES if not (args.rapido and s == "ros")]
    ws = ruta_ws()
    resultados = ejecutar(secciones, ws, ci=args.ci)

    for r in resultados:
        print(f"[{r.estado:5}] {r.seccion:32} {r.nombre:28} {r.detalle}")
    host = platform.node()
    ahora = datetime.now()
    meta = {"fecha": ahora.isoformat(timespec="minutes"), "Equipo": host,
            "Workspace": str(ws), "Secciones": ", ".join(secciones)}
    salida = args.salida or Path(f"informe_diag_{host}_{ahora:%Y%m%d-%H%M}.md")
    salida.write_text(generar_markdown(resultados, meta), encoding="utf-8")
    cuenta = resumen(resultados)
    print(f"\nInforme: {salida.resolve()}  ({cuenta})")
    return 0 if cuenta[FALLO] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
