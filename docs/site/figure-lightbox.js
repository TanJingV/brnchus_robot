(() => {
  const dialog = document.querySelector("#figure-dialog");
  const image = new Image();
  image.id = "figure-dialog-image";
  const caption = document.querySelector("#figure-dialog-caption");
  const area = dialog.querySelector(".zoom-area");
  function zoom(full) {
    image.classList.toggle("full-size", full);
    image.setAttribute("aria-pressed", String(full));
    image.setAttribute("aria-label", full ? "Fit to window" : "Show at full resolution");
  }
  image.tabIndex = 0;
  image.setAttribute("role", "button");
  image.addEventListener("click", () => zoom(!image.classList.contains("full-size")));
  image.addEventListener("keydown", event => {
    if (event.key === "Enter" || event.key === " ") {
      event.preventDefault();
      image.click();
    }
  });
  document.querySelectorAll(".paper-figure img").forEach(source => {
    const button = document.createElement("button");
    button.className = "enlarge";
    button.setAttribute("aria-label", "Enlarge " + source.alt);
    source.replaceWith(button);
    button.append(source);
    button.insertAdjacentHTML("beforeend", '<svg class="icon" aria-hidden="true"><use href="#i-zoom"/></svg>');
    button.addEventListener("click", () => {
      image.src = source.currentSrc || source.src;
      image.alt = source.alt;
      caption.textContent = button.nextElementSibling.textContent;
      zoom(false);
      area.replaceChildren(image);
      dialog.showModal();
      area.scrollTo(0, 0);
    });
  });
  dialog.addEventListener("close", () => image.remove());
})();
