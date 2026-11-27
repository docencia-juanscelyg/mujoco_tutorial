"""Convierte la lista de ``Resultado`` en un informe Markdown.

Separar el formato de las comprobaciones permite probarlo con datos
inventados (ver ``test/test_unit_comprobaciones.py``).
"""
from datetime import datetime

from tutorial_diag.resultado import AVISO, FALLO, ICONO, OK, Resultado


def resumen(resultados: list[Resultado]) -> dict[str, int]:
    """Cuenta cuántos resultados hay de cada estado: {"OK": 20, "AVISO": 1, ...}."""
    return {e: sum(r.estado == e for r in resultados) for e in (OK, AVISO, FALLO)}


def generar_markdown(resultados: list[Resultado], meta: dict[str, str]) -> str:
    """Informe con una cabecera de metadatos y una tabla por sección.

    ``meta`` son pares clave/valor para la cabecera (fecha, equipo...).
    Las secciones aparecen en el orden en que se comprobaron.
    """
    cuenta = resumen(resultados)
    veredicto = "LISTO" if cuenta[FALLO] == 0 else "NO LISTO"
    lineas = [
        "# Informe de diagnóstico – Tutorial MuJoCo + ROS 2", "",
        f"- **Fecha**: {meta.get('fecha', datetime.now().isoformat(timespec='minutes'))}",
        *[f"- **{k}**: {v}" for k, v in meta.items() if k != "fecha"],
        f"- **Veredicto**: **{veredicto}** "
        f"({cuenta[OK]} OK, {cuenta[AVISO]} avisos, {cuenta[FALLO]} fallos)", "",
    ]
    # dict.fromkeys conserva el orden y elimina duplicados.
    secciones = list(dict.fromkeys(r.seccion for r in resultados))
    for s in secciones:
        lineas += [f"## {s}", "", "| Estado | Comprobación | Detalle |", "|---|---|---|"]
        for r in (r for r in resultados if r.seccion == s):
            # Un "|" sin escapar en el detalle partiría la fila de la tabla.
            detalle = r.detalle.replace("|", "\\|").replace("\n", " ")
            lineas.append(f"| {ICONO[r.estado]} {r.estado} | {r.nombre} | {detalle} |")
        lineas.append("")
    return "\n".join(lineas)
