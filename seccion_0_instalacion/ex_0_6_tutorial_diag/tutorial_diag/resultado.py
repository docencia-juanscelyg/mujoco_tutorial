"""Tipo ``Resultado``: una fila del informe de diagnóstico."""
from dataclasses import dataclass

# Estados posibles. AVISO = funciona, pero hay algo mejorable.
OK, AVISO, FALLO = "OK", "AVISO", "FALLO"
# Icono de cada estado en el informe Markdown.
ICONO = {OK: "✅", AVISO: "⚠️", FALLO: "❌"}


@dataclass
class Resultado:
    seccion: str       # título de la sección del informe, p. ej. "Sistema"
    nombre: str        # qué se comprueba, p. ej. "Ubuntu"
    estado: str        # OK | AVISO | FALLO
    detalle: str = ""  # explicación para el usuario
