"""Tipo ``Resultado``: lo que devuelve cada comprobación, y cómo imprimirlo.

Cada comprobación del ejemplo devuelve un ``Resultado`` con tres campos:
nombre corto, estado y una línea de detalle legible. Separar «comprobar» de
«imprimir» permite probar las comprobaciones con pytest sin leer la consola.
"""
from dataclasses import dataclass

# Estados posibles. AVISO = funciona, pero hay algo mejorable.
OK, AVISO, FALLO = "OK", "AVISO", "FALLO"

# Códigos de color ANSI del terminal: verde, amarillo y rojo.
_COLOR = {OK: "\033[32m", AVISO: "\033[33m", FALLO: "\033[31m"}
_RESET = "\033[0m"


@dataclass
class Resultado:
    nombre: str        # p. ej. "ubuntu"
    estado: str        # OK | AVISO | FALLO
    detalle: str = ""  # explicación para el usuario


def imprimir(resultados: list[Resultado], color: bool = True) -> None:
    """Imprime una línea por resultado: ``[OK       ] ubuntu     detalle``."""
    for r in resultados:
        estado = f"{_COLOR[r.estado]}{r.estado:9}{_RESET}" if color else f"{r.estado:9}"
        print(f"[{estado}] {r.nombre:10} {r.detalle}")


def todo_en_verde(resultados: list[Resultado]) -> bool:
    """Verde = ningún FALLO (los AVISO se permiten)."""
    return all(r.estado in (OK, AVISO) for r in resultados)
