"""Convierte los README del tutorial (Markdown de GitHub) en páginas de la web.

Funciones puras, sin MkDocs: reciben texto y devuelven texto. Las usa ``ganchos.py``.

  normalizar          listas, tablas y citas al dialecto de Python-Markdown;
  reescribir_enlaces  aplica una función a cada enlace, sin tocar el código;
  leer_tabla          filas de la tabla de ejemplos (o de secciones) de un README;
  leer_miniaturas     imágenes de la galería HTML de un README;
  tarjeta             una tarjeta de la galería;
  ficheros_citados    qué ficheros nombra un título como ``include/.../a.hpp``;
  insertar_codigo     incrusta los ficheros de un ejemplo junto a su explicación.
"""
import re
from collections.abc import Callable
from dataclasses import dataclass

LENGUAJES = {".py": "python", ".cpp": "cpp", ".hpp": "cpp", ".xml": "xml", ".urdf": "xml",
             ".xacro": "xml", ".yaml": "yaml", ".rviz": "yaml", ".sh": "bash", ".cmake": "cmake",
             ".cfg": "ini", ".ini": "ini"}
VALLA = re.compile(r"^\s*(`{3,})")
ELEMENTO = re.compile(r"^(\s*)([-*]|\d+\.)(\s+)(?=\S)")
ENLACE = re.compile(r"(?<=\]\()([^)\s]+)(?=\))")


@dataclass
class Fichero:
    """Fichero de código de un ejemplo. ``ruta`` es relativa a la carpeta del ejemplo."""
    ruta: str
    texto: str
    url: str                        # el fichero en GitHub

    @property
    def ancla(self) -> str:
        return "codigo-" + re.sub(r"[^a-z0-9]+", "-", self.ruta.lower()).strip("-")

    @property
    def lenguaje(self) -> str:
        nombre = self.ruta.rsplit("/", 1)[-1]
        if nombre == "CMakeLists.txt":
            return "cmake"
        return LENGUAJES.get("." + nombre.rsplit(".", 1)[-1], "text")


# ---------------------------------------------------------------- Markdown
def fuera_de_codigo(lineas: list[str]) -> list[bool]:
    """True en las líneas que no pertenecen a un bloque ``` (ni son sus vallas)."""
    libres, valla = [], None
    for linea in lineas:
        m = VALLA.match(linea)
        if valla is None:
            libres.append(m is None)
            valla = m.group(1) if m else None
        else:
            libres.append(False)
            if linea.strip() == valla:
                valla = None
    return libres


def normalizar(texto: str) -> str:
    """Adapta listas, tablas, bloques de código y citas a Python-Markdown.

    GitHub admite una lista o una tabla pegada al párrafo anterior y anida las
    listas según la columna del texto (2 o 3 espacios). Python-Markdown exige una
    línea en blanco y 4 espacios por nivel. Las citas ``>`` pasan a ser avisos.
    """
    salida: list[str] = []
    niveles: list[int] = []         # columna del texto de cada nivel de lista abierto
    en_lista = False                # la última línea con texto era de una lista
    lineas = texto.split("\n")
    libres = fuera_de_codigo(lineas)

    def separar() -> None:
        if salida and salida[-1]:
            salida.append("")

    i = 0
    while i < len(lineas):
        linea = lineas[i]
        if not linea.strip():
            separar()
            i += 1
            continue
        sangria = len(linea) - len(linea.lstrip())
        while niveles and sangria < niveles[-1]:
            niveles.pop()
        margen, quitar = "    " * len(niveles), niveles[-1] if niveles else 0

        if not libres[i]:                                      # bloque de código entero
            separar()
            while i < len(lineas) and not libres[i]:
                cuerpo = lineas[i]
                cuerpo = cuerpo[min(quitar, len(cuerpo) - len(cuerpo.lstrip())):]
                salida.append(margen + cuerpo if cuerpo.strip() else "")
                i += 1
                if VALLA.match(cuerpo) and set(cuerpo.strip()) == {"`"} \
                        and i < len(lineas) and not libres[i]:
                    separar()                                  # dos bloques seguidos
            separar()
            en_lista = bool(niveles)
            continue

        if linea.startswith(">"):                              # cita -> aviso
            cita = []
            while i < len(lineas) and lineas[i].startswith(">"):
                cita.append(re.sub(r"^> ?", "", lineas[i]))
                i += 1
            m = re.match(r"\*\*(Tipo[^*]*):\*\* ?(.*)", cita[0])
            tipo, titulo = ("info", m.group(1)) if m else ("note", "Nota")
            if m:
                cita[0] = m.group(2)[:1].upper() + m.group(2)[1:]
            separar()
            salida.append(f'!!! {tipo} "{titulo}"')
            salida.append("")
            salida += ["    " + c if c else "" for c in normalizar("\n".join(cita)).split("\n")]
            separar()
            en_lista = False
            continue

        m = ELEMENTO.match(linea)
        if m:
            previa_es_texto = bool(salida and salida[-1]) and not ELEMENTO.match(salida[-1])
            if not en_lista or (previa_es_texto and (niveles or salida[-1].startswith("    "))):
                separar()
            salida.append(f"{margen}{m.group(2)} {linea[m.end():]}")
            niveles.append(m.end())
            en_lista = True
        else:
            es_tabla = linea.lstrip().startswith("|")
            if es_tabla and salida and not salida[-1].lstrip().startswith("|"):
                separar()
            salida.append(margen + linea.lstrip() if niveles else linea)
            # Una línea sin sangría pegada a la lista es su continuación.
            en_lista = bool(niveles) or (en_lista and len(salida) > 1 and bool(salida[-2]))
        i += 1
    return "\n".join(salida).strip("\n") + "\n"


def reescribir_enlaces(texto: str, resolver: Callable[[str], str]) -> str:
    """Aplica ``resolver`` al destino de cada enlace o imagen, fuera de los bloques."""
    lineas = texto.split("\n")
    for i, libre in enumerate(fuera_de_codigo(lineas)):
        if libre:
            lineas[i] = ENLACE.sub(lambda m: resolver(m.group(1)), lineas[i])
    return "\n".join(lineas)


# ---------------------------------------------------------------- tablas y tarjetas
def leer_tabla(texto: str) -> tuple[str, list[list[str]]]:
    """Primera tabla cuyas filas enlazan a carpetas: (texto exacto, celdas de cada fila)."""
    for m in re.finditer(r"(?:^\|.*\|[ \t]*\n)+", texto, re.M):
        filas = [[c.strip() for c in re.split(r"(?<!\\)\|", ln)[1:-1]]
                 for ln in m.group(0).splitlines()[2:]]
        if filas and all(re.search(r"\]\([^)]+/\)", " ".join(f[:2])) for f in filas):
            return m.group(0), filas
    raise ValueError("el README no tiene una tabla que enlace a carpetas")


def leer_miniaturas(texto: str) -> tuple[str, dict[str, tuple[str, str]]]:
    """Galería ``<table>``: (texto exacto, {carpeta: (imagen, título)})."""
    m = re.search(r"^<table>.*?^</table>\n", texto, re.S | re.M)
    if not m:
        raise ValueError("el README no tiene galería <table>")
    imagenes: dict[str, tuple[str, str]] = {}
    for href, src, alt in re.findall(r'<a href="([^"]+)"><img src="([^"]+)"[^>]*alt="([^"]+)"',
                                     m.group(0)):
        imagenes.setdefault(href.removesuffix("README.md").rstrip("/"), (src, alt))
    return m.group(0), imagenes


def lenguajes_de(tipo: str) -> str:
    """Lenguajes (``python``, ``cpp``) según la columna «Tipo» de la tabla."""
    cpp = "C++" in tipo
    # «launch + config» (4.1): los launch y los scripts son Python.
    python = "Py" in tipo or not cpp
    return " ".join(n for n, si in (("python", python), ("cpp", cpp)) if si)


def tarjeta(titulo: str, enlace: str, imagen: str, texto: str, tipo: str = "",
            opcional: bool = False) -> str:
    """Una tarjeta de ``<div class="grid cards">`` (elemento de lista)."""
    etiquetas = ""
    if tipo:
        nivel = "opcional" if opcional else "nucleo"
        etiquetas = f'<span class="etiqueta" data-filtros="{lenguajes_de(tipo)} {nivel}">{tipo}</span>'
        if opcional:
            etiquetas += ' <span class="etiqueta etiqueta--opcional">Opcional</span>'
        etiquetas = f"    {etiquetas}\n\n"
    return (f"-   [![{titulo}]({imagen}){{ .off-glb loading=lazy }}]({enlace})\n\n"
            f"    **[{titulo}]({enlace})**\n\n{etiquetas}    {texto}\n")


def rejilla(tarjetas: list[str]) -> str:
    return '<div class="grid cards galeria" markdown>\n\n' + "\n".join(tarjetas) + "\n</div>\n"


# ---------------------------------------------------------------- código
def ficheros_citados(titulo: str, rutas: list[str]) -> list[str]:
    """Rutas que nombra un título: ``src/a.cpp``, ``include/.../a.hpp``, ``a.hpp/.cpp``, ``launch/``."""
    citadas: list[str] = []
    for nombre in re.findall(r"`([^`]+)`", titulo):
        doble = re.fullmatch(r"(.+)\.(\w+)/\.(\w+)", nombre)
        nombres = [f"{doble[1]}.{doble[2]}", f"{doble[1]}.{doble[3]}"] if doble else [nombre]
        for n in nombres:
            patron = re.escape(n).replace(re.escape("..."), ".*")
            patron = rf"(?:.*/)?{patron}" + (".*" if n.endswith("/") else "")
            citadas += [r for r in rutas if re.fullmatch(patron, r) and r not in citadas]
    return citadas


def desplegable(f: Fichero) -> str:
    """Bloque plegado con el código. La valla es más larga que cualquiera del fichero."""
    valla = "`" * max([3] + [len(v) + 1 for v in re.findall(r"`{3,}", f.texto)])
    lineas = f.texto.rstrip("\n").count("\n") + 1
    return (f"\n/// details | `{f.ruta}` · {lineas} {'línea' if lineas == 1 else 'líneas'}\n"
            f"    type: codigo\n    attrs: {{id: {f.ancla}}}\n\n"
            f"[Ver en GitHub]({f.url})\n\n"
            f'{valla}{f.lenguaje} linenums="1"\n' + f.texto.rstrip("\n") + f"\n{valla}\n\n///\n")


def insertar_codigo(texto: str, ficheros: list[Fichero]) -> str:
    """Incrusta cada fichero una sola vez, en el lugar donde se explica:

      1. bajo el título ``### `fichero` `` de «Recorrido por los componentes»;
      2. los de ``test/``, al final de «Tests»;
      3. los demás, en «Más ficheros del ejemplo», al final de la página.

    «Estructura del ejemplo» termina con un índice de enlaces a todos ellos.
    """
    pendientes = {f.ruta: f for f in ficheros}
    lineas = texto.split("\n")
    libres = fuera_de_codigo(lineas)
    salida: list[str] = []
    seccion = ""

    def cerrar_seccion() -> None:
        if seccion.startswith("Estructura"):
            indice = " · ".join(f"[`{f.ruta}`](#{f.ancla})" for f in ficheros)
            salida.extend(["", f"**Abrir el código:** {indice}", ""])
        elif seccion.startswith("Tests"):
            for ruta in [r for r in pendientes if "test" in r.split("/")[:-1]]:
                salida.append(desplegable(pendientes.pop(ruta)))

    for linea, libre in zip(lineas, libres):
        if libre and linea.startswith("## "):
            cerrar_seccion()
            seccion = linea[3:]
        salida.append(linea)
        if libre and linea.startswith("### "):
            for ruta in ficheros_citados(linea, list(pendientes)):
                salida.append(desplegable(pendientes.pop(ruta)))
    cerrar_seccion()
    if pendientes:
        salida += ["", "## Más ficheros del ejemplo", ""]
        salida += [desplegable(f) for f in pendientes.values()]
    return "\n".join(salida)
