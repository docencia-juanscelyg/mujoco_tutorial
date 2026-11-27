#!/usr/bin/env python3
"""Revisa que la documentación y el código cumplen las convenciones del tutorial.

    python3 tools/revisar_readmes.py          # código de salida 0 si no hay errores

Comprobaciones (solo biblioteca estándar, sin ROS ni MuJoCo):

  enlace-vuelta   Todos los README (salvo el principal) y docs/*.md empiezan con
                  ``[← Volver …](…)``.
  secciones       Los README de ejemplo tienen la línea ``> **Tipo de ejemplo:**`` y
                  las secciones obligatorias, en orden.
  diagrama        «Cómo funciona por dentro» incluye un bloque ```mermaid y ningún
                  bloque sin lenguaje (los antiguos diagramas ASCII).
  imagen          «Salida esperada» incluye una imagen.
  enlaces         Los enlaces e imágenes relativos apuntan a ficheros que existen.
                  Se omiten los que salen del repositorio (p. ej. a src/Thirdparty).
  prohibido       En el código y la documentación: ``TODO``, rutas personales
                  (/home/<usuario real>), ``find_package(mujoco)`` y la versión C de
                  MuJoCo escrita a mano en el código, como ``== "3.12.0"`` (debe
                  leerse de versions.yaml). Los comentarios no cuentan.
"""
import re
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
SECCIONES_EJEMPLO = ["Qué aprenderás", "Requisitos previos", "Ejecutarlo", "Salida esperada",
                     "Estructura del ejemplo", "Recorrido por los componentes",
                     "Cómo funciona por dentro", "Tests", "Problemas frecuentes",
                     "Para saber más"]
IGNORAR_DIRS = {".git", ".pytest_cache", "__pycache__", "build", "install", "log"}
EXT_CODIGO = {".py", ".cpp", ".hpp", ".h", ".sh", ".xml", ".yaml", ".yml", ".txt", ".cmake",
              ".in"}
ENLACE = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)|<img [^>]*src=\"([^\"]+)\"|"
                    r"<a [^>]*href=\"([^\"]+)\"")
BLOQUE = re.compile(r"^```(\w*)[^\n]*\n.*?^```[ \t]*$", re.S | re.M)

errores: list[str] = []


def error(fichero: Path, regla: str, texto: str) -> None:
    errores.append(f"{fichero.relative_to(RAIZ)}: [{regla}] {texto}")


def ficheros(patron: str) -> list[Path]:
    return sorted(p for p in RAIZ.glob(patron)
                  if not IGNORAR_DIRS.intersection(p.relative_to(RAIZ).parts))


def seccion(texto: str, titulo: str) -> str | None:
    """Cuerpo de la sección ``## titulo…`` hasta la siguiente ``## ``, sin los bloques."""
    m = re.search(rf"^## {re.escape(titulo)}.*?$(.*?)(?=^## |\Z)", texto, re.S | re.M)
    return m.group(1) if m else None


def sin_bloques(texto: str) -> str:
    return BLOQUE.sub("", texto)


def revisar_markdown(f: Path) -> None:
    texto = f.read_text(encoding="utf-8")
    es_principal = f == RAIZ / "README.md"
    if not es_principal and not texto.startswith("[← Volver"):
        error(f, "enlace-vuelta", "la primera línea debe ser [← Volver …](…)")

    if re.fullmatch(r"seccion_\d+_[^/]+/ex_[^/]+/README\.md", str(f.relative_to(RAIZ))):
        if "> **Tipo de ejemplo:**" not in texto:
            error(f, "secciones", "falta la línea > **Tipo de ejemplo:**")
        titulos = re.findall(r"^## (.+)$", sin_bloques(texto), re.M)
        posiciones = []
        for s in SECCIONES_EJEMPLO:
            i = next((n for n, t in enumerate(titulos) if t.startswith(s)), None)
            if i is None:
                error(f, "secciones", f"falta la sección «{s}»")
            else:
                posiciones.append(i)
        if posiciones != sorted(posiciones):
            error(f, "secciones", "las secciones obligatorias no están en orden")
        dentro = seccion(texto, "Cómo funciona por dentro")
        if dentro is not None:
            lenguajes = [m.group(1) for m in BLOQUE.finditer(dentro)]
            if "mermaid" not in lenguajes:
                error(f, "diagrama", "«Cómo funciona por dentro» sin diagrama mermaid")
            if "" in lenguajes:
                error(f, "diagrama", "«Cómo funciona por dentro» con un bloque sin lenguaje "
                      "(¿diagrama ASCII?)")
        salida = seccion(texto, "Salida esperada")
        if salida is not None and not re.search(r"!\[[^\]]*\]\(|<img ", salida):
            error(f, "imagen", "«Salida esperada» sin imagen")

    for m in ENLACE.finditer(sin_bloques(texto)):
        destino = next(g for g in m.groups() if g)
        if re.match(r"[a-z]+:", destino) or destino.startswith("#"):
            continue                                  # http(s), mailto o ancla interna
        ruta = (f.parent / destino.split("#")[0]).resolve()
        if not ruta.is_relative_to(RAIZ):
            continue                                  # fuera del repo (src/Thirdparty…)
        if not ruta.exists():
            error(f, "enlaces", f"no existe: {destino}")


def revisar_prohibido(f: Path, version_c: str) -> None:
    texto = f.read_text(encoding="utf-8", errors="replace")
    rel = f.relative_to(RAIZ)
    if re.search(r"\bTODO\b", texto) and rel != Path("tools/revisar_readmes.py"):
        error(f, "prohibido", "contiene TODO")
    for m in re.finditer(r"/home/(?!<usuario>)[A-Za-z0-9_.-]+", texto):
        error(f, "prohibido", f"ruta personal: {m.group(0)}")
    codigo = "\n".join(ln for ln in texto.splitlines()
                       if not ln.lstrip().startswith(("#", "//")))   # sin comentarios
    if f.name == "CMakeLists.txt" and re.search(r"find_package\(\s*mujoco[\s)]", codigo):
        error(f, "prohibido", "find_package(mujoco): usar find_package(mujoco_vendor)")
    if f.suffix in {".py", ".cpp", ".hpp", ".h"} and f.parent.name != "test" \
            and re.search(rf"[=(,]\s*[\"']{re.escape(version_c)}[\"']", codigo) \
            and rel.parts[0] != "tools":
        error(f, "prohibido", f"versión {version_c} escrita a mano: leerla de versions.yaml")


def main() -> int:
    version_c = re.search(r'^\s*c:\s*"([\d.]+)"', (RAIZ / "versions.yaml").read_text(),
                          re.M).group(1)
    markdown = ficheros("**/*.md")
    for f in markdown:
        revisar_markdown(f)
    for f in ficheros("**/*"):
        if f.is_file() and (f.suffix in EXT_CODIGO or f.suffix == ".md") \
                and f.name != "versions.yaml":
            revisar_prohibido(f, version_c)
    for e in errores:
        print(e)
    print(f"\n{len(markdown)} ficheros Markdown revisados, {len(errores)} errores")
    return 1 if errores else 0


if __name__ == "__main__":
    sys.exit(main())
