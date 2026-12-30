"""Ganchos (hooks) de MkDocs: crean las páginas de la web a partir del repositorio.

No hay copias que mantener: cada README es una página y el código se lee de sus
ficheros al construir. Orden en el que MkDocs llama a estas funciones:

  on_config         índice de ejemplos y menú de navegación (de las tablas de los README);
  on_files          añade los README, docs/, las imágenes y la galería como páginas;
  on_page_markdown  adapta el Markdown (``adaptar.py``) e incrusta el código.
"""
import posixpath
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml
from mkdocs.structure.files import File

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "web"))
import adaptar  # noqa: E402

GITHUB = "https://github.com/docencia-juanscelyg/mujoco_tutorial"
GALERIA = "galeria.md"
APOYO = "common/tutorial_versions/README.md"
IMAGENES = (".gif", ".png")
MARCA = "@@TARJETAS@@"              # hueco de las tarjetas mientras se adapta el texto
BOTONES = """[Ver la galería](galeria.md){ .md-button .md-button--primary }
[Instalar](docs/instalacion.md){ .md-button }
"""


@dataclass
class Ejemplo:
    carpeta: str                    # seccion_2_robotica/ex_2_1_jacobianos
    titulo: str                     # 2.1 Jacobianos
    imagen: str                     # ruta desde la raíz del repositorio
    tipo: str
    texto: str                      # «Qué muestra», con enlaces relativos a su sección
    opcional: bool


@dataclass
class Seccion:
    carpeta: str
    titulo: str                     # 2 – Robótica sin ROS
    imagen: str
    texto: str
    ejemplos: list[Ejemplo]


SECCIONES: list[Seccion] = []
REPO: list[str] = []                # ficheros del repositorio, rutas desde la raíz
PAGINAS: set[str] = set()           # los que son páginas de la web


# ---------------------------------------------------------------- lectura del repositorio
def ficheros_repo() -> list[str]:
    """Ficheros con seguimiento y nuevos, sin los ignorados (build/, __pycache__...)."""
    r = subprocess.run(["git", "ls-files", "-co", "--exclude-standard"], cwd=RAIZ,
                       capture_output=True, text=True, check=True)
    return sorted(f for f in set(r.stdout.splitlines()) if (RAIZ / f).is_file())


def leer(ruta: str) -> str:
    return (RAIZ / ruta).read_text(encoding="utf-8")


def carpeta_de(celda: str) -> str:
    return re.search(r"\]\(([^)]+)/\)", celda).group(1)


def leer_secciones() -> list[Seccion]:
    """Recorre la tabla del README principal y la de cada sección."""
    principal = leer("README.md")
    _, filas = adaptar.leer_tabla(principal)
    _, miniaturas = adaptar.leer_miniaturas(principal)
    secciones = []
    for enlace, texto in filas:
        carpeta = carpeta_de(enlace)
        readme = leer(f"{carpeta}/README.md")
        _, imagenes = adaptar.leer_miniaturas(readme)
        ejemplos = []
        for numero, celda, tipo, muestra in adaptar.leer_tabla(readme)[1]:
            ex = carpeta_de(celda)
            imagen, titulo = imagenes[ex]
            ejemplos.append(Ejemplo(f"{carpeta}/{ex}", titulo, f"{carpeta}/{imagen}", tipo, muestra,
                                    "[O]" in numero))
        secciones.append(Seccion(carpeta, re.search(r"\[([^\]]+)\]", enlace).group(1),
                                 miniaturas[carpeta][0], texto, ejemplos))
    return secciones


def codigo_de(carpeta: str) -> list[adaptar.Fichero]:
    """Ficheros de texto no vacíos del ejemplo, sin el README ni las imágenes."""
    codigo = []
    for ruta in REPO:
        if ruta.startswith(carpeta + "/") and not ruta.endswith((".md", *IMAGENES)):
            texto = leer(ruta)
            if texto.strip():
                codigo.append(adaptar.Fichero(ruta.removeprefix(carpeta + "/"), texto,
                                              f"{GITHUB}/blob/main/{ruta}"))
    return codigo


# ---------------------------------------------------------------- enlaces
def resolver(destino: str, origen: str, pagina: str) -> str:
    """Traduce un enlace escrito en ``origen`` para la página ``pagina``.

    Carpeta con README -> su página. Otro fichero del repositorio -> GitHub.
    ``src/Thirdparty/...`` -> el repositorio original, en el commit de versions.yaml.
    """
    if re.match(r"[a-z]+:", destino) or destino.startswith("#"):
        return destino
    ruta, almohadilla, ancla = destino.partition("#")
    ruta = posixpath.normpath(posixpath.join(posixpath.dirname(origen), ruta))
    if ruta.startswith("../Thirdparty/"):
        carpeta, _, resto = ruta.removeprefix("../Thirdparty/").partition("/")
        for fuente in yaml.safe_load(leer("versions.yaml"))["fuentes"].values():
            repo = fuente["repo"].removesuffix(".git")
            if repo.endswith("/" + carpeta):
                return f"{repo}/blob/{fuente['ref']}/{resto}"
    for candidata in (ruta, posixpath.join(ruta, "README.md")):
        if candidata in PAGINAS or candidata.endswith(IMAGENES):
            return posixpath.relpath(candidata, posixpath.dirname(pagina) or ".") + almohadilla + ancla
    return f"{GITHUB}/{'tree' if (RAIZ / ruta).is_dir() else 'blob'}/main/{ruta}{almohadilla}{ancla}"


def tarjetas_ejemplos(seccion: Seccion, pagina: str) -> str:
    origen = f"{seccion.carpeta}/README.md"
    return adaptar.rejilla([
        adaptar.tarjeta(e.titulo, resolver(f"{e.carpeta}/", "README.md", pagina),
                        resolver(e.imagen, "README.md", pagina),
                        adaptar.reescribir_enlaces(e.texto, lambda d: resolver(d, origen, pagina)),
                        e.tipo, e.opcional)
        for e in seccion.ejemplos])


# ---------------------------------------------------------------- páginas generadas
def pagina_galeria() -> str:
    botones = "".join(f'<button type="button" class="md-button" data-filtro="{f}">{t}</button>\n'
                      for f, t in (("", "Todos"), ("python", "Python"), ("cpp", "C++"),
                                   ("nucleo", "Núcleo"), ("opcional", "Opcionales")))
    partes = ["# Galería de ejemplos\n",
              "Todos los ejemplos del tutorial en marcha. Pulsa uno para ver su explicación y su "
              "código.\n",
              f'<div class="filtros" role="group" aria-label="Filtrar ejemplos">\n{botones}</div>\n']
    for s in SECCIONES:
        partes += [f"## {s.titulo}\n", tarjetas_ejemplos(s, GALERIA)]
    return "\n".join(partes)


def tarjetas_secciones() -> str:
    return adaptar.rejilla([
        adaptar.tarjeta(s.titulo, resolver(f"{s.carpeta}/", "README.md", "README.md"), s.imagen,
                        s.texto) for s in SECCIONES])


# ---------------------------------------------------------------- eventos de MkDocs
def on_config(config):
    REPO[:] = ficheros_repo()
    SECCIONES[:] = leer_secciones()
    PAGINAS.clear()
    PAGINAS.update({"README.md", GALERIA, "docs/instalacion.md", "docs/FAQ.md", APOYO})
    ejemplos = []
    for s in SECCIONES:
        PAGINAS.update({f"{s.carpeta}/README.md", *(f"{e.carpeta}/README.md" for e in s.ejemplos)})
        ejemplos.append({s.titulo: [f"{s.carpeta}/README.md",
                                    *({e.titulo: f"{e.carpeta}/README.md"} for e in s.ejemplos)]})
    sin_pagina = [f for f in REPO if re.fullmatch(r"seccion_[^/]+/ex_[^/]+/README\.md", f)
                  and f not in PAGINAS]
    if sin_pagina:
        raise ValueError(f"ejemplos que faltan en la tabla de su sección: {sin_pagina}")
    config.nav = [{"Inicio": "README.md"}, {"Galería": GALERIA},
                  {"Instalación": "docs/instalacion.md"}, {"Ejemplos": ejemplos},
                  {"FAQ": "docs/FAQ.md"}, {"Versiones": APOYO}]
    config.watch.append(str(RAIZ))              # mkdocs serve: recarga al editar un README
    return config


def on_files(files, config):
    carpetas = {posixpath.dirname(p) for p in PAGINAS}
    for ruta in REPO:
        imagen_de_pagina = ruta.endswith(IMAGENES) \
            and posixpath.dirname(posixpath.dirname(ruta)) in carpetas
        if ruta in PAGINAS or imagen_de_pagina:
            fichero = File.generated(config, ruta, abs_src_path=str(RAIZ / ruta))
            fichero.edit_uri = ruta                 # botón «editar» -> el README en GitHub
            files.append(fichero)
    files.append(File.generated(config, GALERIA, content=pagina_galeria()))
    return files


def on_page_markdown(markdown, page, config, files):
    origen = page.file.src_uri
    if origen in ("README.md", GALERIA):
        page.meta["hide"] = ["navigation"]                       # sin subpáginas que listar
    if origen == GALERIA:
        return markdown
    texto = re.sub(r"\A\[← Volver[^\n]*\n+", "", markdown)      # el menú ya lleva de vuelta
    seccion = next((s for s in SECCIONES if origen == f"{s.carpeta}/README.md"), None)
    tarjetas = ""
    if origen == "README.md" or seccion:
        # La tabla y la galería HTML se funden en una rejilla de tarjetas.
        tarjetas = tarjetas_ejemplos(seccion, origen) if seccion else tarjetas_secciones()
        texto = texto.replace(adaptar.leer_tabla(texto)[0], MARCA + "\n")
        texto = texto.replace(adaptar.leer_miniaturas(texto)[0], "" if seccion else BOTONES)
        texto = re.sub(r"^\[!\[CI\].*\n", "", texto, flags=re.M)     # CI y enlace a la web
        if seccion:                                             # lo dice cada tarjeta
            texto = re.sub(r"^\[N\] núcleo.*\n", "", texto, flags=re.M)
    texto = adaptar.reescribir_enlaces(texto, lambda d: resolver(d, origen, origen))
    texto = adaptar.normalizar(texto).replace(MARCA, tarjetas)
    # Los GIF sueltos llevan reproductor (recursos/js/animaciones.js).
    texto = re.sub(r"(!\[[^\]]*\]\([^)]+\.gif\))(?!\{)", r"\1{ .animacion .off-glb }", texto)
    # Mermaid fija en oscuro los textos de los cronogramas: se muestran siempre en claro.
    texto = re.sub(r"^```mermaid\ngantt\n.*?^```$", r'<div class="cronograma" '
                   r'data-md-color-scheme="default" markdown>\n\n\g<0>\n\n</div>', texto,
                   flags=re.M | re.S)
    if "/ex_" in origen or origen == APOYO:
        ficheros = codigo_de(posixpath.dirname(origen))
        texto = adaptar.insertar_codigo(texto, ficheros)
        for f in ficheros:
            if texto.count(f"attrs: {{id: {f.ancla}}}") != 1:
                raise ValueError(f"{origen}: {f.ruta} no se ha incrustado exactamente una vez")
    return texto
