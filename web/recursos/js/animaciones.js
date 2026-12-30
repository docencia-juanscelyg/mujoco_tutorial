/* Reproductor para los GIF de los ejemplos: pausa, fotograma a fotograma, barra y
   velocidad. Decodifica el GIF en el navegador con ImageDecoder (WebCodecs); si el
   navegador no lo tiene o algo falla, se queda el GIF normal. */
(() => {
  const ICONOS = {
    reproducir: "M8 5.14v14l11-7z",
    pausar: "M14 19h4V5h-4M6 19h4V5H6z",
    anterior: "M20 5v14L9.500 12zM5 5h2v14H5z",
    siguiente: "M4 5v14l10.500-7zM17 5h2v14h-2z",
  };

  function boton(etiqueta, icono, alPulsar) {
    const b = document.createElement("button");
    b.type = "button";
    b.addEventListener("click", alPulsar);
    b.poner = (texto, nombre) => {
      b.title = texto;
      b.setAttribute("aria-label", texto);
      b.innerHTML = `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="${ICONOS[nombre]}"/></svg>`;
    };
    b.poner(etiqueta, icono);
    return b;
  }

  async function montar(img) {
    const respuesta = await fetch(img.currentSrc || img.src);
    const gif = new ImageDecoder({ data: await respuesta.arrayBuffer(), type: "image/gif" });
    await gif.tracks.ready;
    await gif.completed;       // el n.º de fotogramas solo es definitivo al final
    const total = gif.tracks.selectedTrack.frameCount;
    if (total < 2 || !img.isConnected) return gif.close();

    const lienzo = document.createElement("canvas");
    lienzo.setAttribute("role", "img");
    lienzo.setAttribute("aria-label", `Animación: ${img.alt}`);
    const pincel = lienzo.getContext("2d");

    let actual = 0;            // fotograma dibujado
    let duracion = 100;        // ms que dura en el GIF
    let enMarcha = !matchMedia("(prefers-reduced-motion: reduce)").matches;
    let visible = false;
    let temporizador = 0;
    let pedido = null;         // último fotograma pedido mientras se dibuja otro
    let dibujando = false;

    async function dibujar(k) {
      pedido = k;
      if (dibujando) return;
      dibujando = true;
      try {
        while (pedido !== null) {
          actual = pedido;
          pedido = null;
          const { image } = await gif.decode({ frameIndex: actual });
          if (lienzo.width !== image.displayWidth || lienzo.height !== image.displayHeight) {
            lienzo.width = image.displayWidth;
            lienzo.height = image.displayHeight;
          }
          pincel.drawImage(image, 0, 0);
          duracion = (image.duration || 100000) / 1000;
          image.close();
          barra.value = actual;
          contador.value = `${actual + 1} / ${total}`;
        }
      } finally {
        dibujando = false;
      }
    }

    function programar() {
      clearTimeout(temporizador);
      if (!enMarcha || !visible) return;
      temporizador = setTimeout(async () => {
        await dibujar((actual + 1) % total);
        programar();
      }, duracion / Number(velocidad.value));
    }

    function marcha(si) {
      enMarcha = si;
      if (si) play.poner("Pausar", "pausar");
      else play.poner("Reproducir", "reproducir");
      programar();
    }

    async function saltar(k) {
      marcha(false);
      await dibujar((k + total) % total);
    }

    const play = boton("Reproducir", "reproducir", () => marcha(!enMarcha));
    const anterior = boton("Fotograma anterior", "anterior", () => saltar(actual - 1));
    const siguiente = boton("Fotograma siguiente", "siguiente", () => saltar(actual + 1));

    const barra = document.createElement("input");
    Object.assign(barra, { type: "range", min: 0, max: total - 1, value: 0 });
    barra.setAttribute("aria-label", "Fotograma");
    barra.addEventListener("input", () => saltar(Number(barra.value)));

    const contador = document.createElement("output");

    const velocidad = document.createElement("select");
    velocidad.setAttribute("aria-label", "Velocidad");
    for (const v of [0.25, 0.5, 1, 2]) {
      velocidad.add(new Option(`${String(v).replace(".", ",")}×`, v, v === 1, v === 1));
    }
    velocidad.addEventListener("change", programar);

    await dibujar(0);

    const mandos = document.createElement("div");
    mandos.className = "reproductor__mandos";
    mandos.append(play, anterior, siguiente, barra, contador, velocidad);
    const marco = document.createElement("div");
    marco.className = "reproductor";
    marco.append(lienzo, mandos);
    img.replaceWith(marco);

    // Fuera de la pantalla no se gasta CPU.
    new IntersectionObserver(([entrada]) => {
      if (!lienzo.isConnected) return gif.close();        // se ha cambiado de página
      visible = entrada.isIntersecting;
      programar();
    }).observe(lienzo);
    marcha(enMarcha);
  }

  // document$ de Material: se emite en cada página, también con navegación instantánea.
  document$.subscribe(() => {
    if (!("ImageDecoder" in window)) return;
    for (const img of document.querySelectorAll("img.animacion")) {
      img.classList.remove("animacion");
      montar(img).catch((error) => console.warn(`Se deja el GIF ${img.src}:`, error));
    }
  });
})();
