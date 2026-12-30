[← Volver al índice del tutorial](../README.md)

# Página web del tutorial

La web (<https://docencia-juanscelyg.github.io/mujoco_tutorial/>) se genera con [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/) a partir de los README y del código del repositorio. **No hay contenido que mantener aquí**: al cambiar un README, una imagen o un fichero de código, la web cambia sola.

## Construirla

Necesita `git`, `python3-venv` y `python3-yaml`. No necesita ROS ni MuJoCo.

```bash
python3 tools/construir_web.py --servir   # http://127.0.0.1:8000/mujoco_tutorial/, se recarga al editar
python3 tools/construir_web.py            # deja la web en build/web
```

El workflow [web.yml](../.github/workflows/web.yml) la construye en cada pull request y la publica en GitHub Pages en cada push a `main`. Hay que activarlo una vez en el repositorio: *Settings → Pages → Source: GitHub Actions*.

## Ficheros

| Fichero | Qué hace |
|---|---|
| `mkdocs.yml` | Tema, idioma, plugins y extensiones de Markdown |
| `ganchos.py` | Crea las páginas y el menú a partir de las tablas de los README, y traduce los enlaces |
| `adaptar.py` | Adapta el Markdown de GitHub al de MkDocs, crea las tarjetas e incrusta el código |
| `recursos/css/urjc.css` | Colores (a partir de los corporativos de la URJC), tarjetas y reproductor |
| `recursos/js/animaciones.js` | Reproductor de los GIF: pausa, fotograma a fotograma, barra y velocidad |
| `recursos/js/galeria.js` | Filtros de la galería |

Las versiones de los paquetes están en la sección `web` de [versions.yaml](../versions.yaml).

## Añadir un ejemplo

Basta con lo que ya pide el formato del tutorial: su README, una fila en la tabla de la sección y su miniatura en la galería. La construcción falla si falta alguno, si un enlace no existe o si un fichero de código no aparece en la página.

El código de cada fichero se incrusta bajo el título `### ` de «Recorrido por los componentes» que lo nombra entre comillas invertidas; los tests, al final de «Tests»; y el resto, al final de la página.
