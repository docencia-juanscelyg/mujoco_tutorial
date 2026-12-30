/* Filtros de la galería: ocultan las tarjetas que no llevan la etiqueta elegida y los
   títulos de las secciones que se quedan vacías. */
document$.subscribe(() => {
  const botones = document.querySelectorAll("[data-filtro]");

  function filtrar(elegido) {
    for (const b of botones) b.setAttribute("aria-pressed", String(b === elegido));
    const filtro = elegido.dataset.filtro;
    for (const rejilla of document.querySelectorAll(".galeria")) {
      let visibles = 0;
      for (const tarjeta of rejilla.querySelectorAll(":scope > ul > li")) {
        const etiquetas = tarjeta.querySelector("[data-filtros]").dataset.filtros.split(" ");
        tarjeta.hidden = Boolean(filtro) && !etiquetas.includes(filtro);
        visibles += tarjeta.hidden ? 0 : 1;
      }
      rejilla.hidden = visibles === 0;
      rejilla.previousElementSibling.hidden = visibles === 0;
    }
  }

  for (const b of botones) b.addEventListener("click", () => filtrar(b));
  if (botones.length) filtrar(botones[0]);
});
