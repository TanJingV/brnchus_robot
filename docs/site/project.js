(() => {
  const $ = selector => document.querySelector(selector);
  const menu = $("#menu");
  const nav = $("#navigation");
  const anchors = [...nav.querySelectorAll("a")];

  function setMenu(open) {
    menu.setAttribute("aria-expanded", String(open));
    nav.classList.toggle("open", open);
    if (open) anchors[0].focus({ preventScroll: true });
  }
  menu.addEventListener("click", () => setMenu(!nav.classList.contains("open")));
  document.addEventListener("click", event => {
    if (!menu.contains(event.target)) setMenu(false);
  });
  document.addEventListener("keydown", event => {
    if (event.key === "Escape" && nav.classList.contains("open")) {
      setMenu(false);
      menu.focus();
    }
  });
  document.addEventListener("focusin", event => {
    if (!nav.contains(event.target) && !menu.contains(event.target)) setMenu(false);
  });

  const sections = anchors.map(a => $(a.hash));
  let pending = false;
  function markSection() {
    const cutoff = Math.min(190, window.innerHeight / 3);
    const index = sections.reduce((cur, el, i) => el.getBoundingClientRect().top < cutoff ? i : cur, 0);
    anchors.forEach((a, i) => {
      if (i === index) a.setAttribute("aria-current", "location");
      else a.removeAttribute("aria-current");
    });
    pending = false;
  }
  function scheduleNav() {
    if (!pending) requestAnimationFrame(markSection);
    pending = true;
  }
  window.addEventListener("scroll", scheduleNav, { passive: true });
  window.addEventListener("resize", scheduleNav);
  markSection();

  document.querySelectorAll("dialog").forEach(dialog => {
    dialog.querySelector("[data-close]").addEventListener("click", () => dialog.close());
    dialog.addEventListener("click", event => {
      if (event.target !== dialog) return;
      const r = dialog.getBoundingClientRect();
      if (event.clientX < r.left || event.clientX > r.right ||
          event.clientY < r.top || event.clientY > r.bottom) dialog.close();
    });
  });
  $("#guide-open").addEventListener("click", () => $("#guide").showModal());

  // The coordinates use the same orthographic projection as the airway mesh.
  async function preparePaths() {
    const response = await fetch("assets/paths.json");
    if (!response.ok) throw new Error("Path index unavailable");
    const paths = await response.json();
    const trace = $("#route");
    const tip = $("#tip");
    const selector = $("#path-label");
    const pathName = i => "Path " + String(i + 1).padStart(2, "0") + " of " + paths.length;
    selector.replaceChildren(...paths.map((_, i) => new Option(pathName(i), String(i))));
    const simulation = $("#sim-path");
    simulation.replaceChildren(...paths.map((_, i) => new Option(pathName(i), String(i))));
    let index = 7;
    function move(step) {
      index = (index + step + paths.length) % paths.length;
      const [length, points] = paths[index];
      const end = points[points.length - 1];
      trace.setAttribute("d", "M" + points.map(point => point.join(",")).join(" "));
      tip.setAttribute("cx", end[0]);
      tip.setAttribute("cy", end[1]);
      selector.value = simulation.value = String(index);
      simulation.dataset.length = length;
      simulation.dispatchEvent(new Event("pathchange"));
      $("#path-length").textContent = length.toFixed(1) + " mm";
      if (!matchMedia("(prefers-reduced-motion: reduce)").matches) {
        const group = $(".trace");
        group.getAnimations().forEach(animation => animation.cancel());
        group.animate([{ opacity: .45 }, { opacity: 1 }], { duration: 300, easing: "ease-out" });
      }
    }
    move(0);
    simulation.addEventListener("change", () => move(Number(simulation.value) - index));
    selector.addEventListener("change", () => move(Number(selector.value) - index));
    $("#path-prev").addEventListener("click", () => move(-1));
    $("#path-next").addEventListener("click", () => move(1));
    $(".path-selector").addEventListener("keydown", event => {
      if (event.target === selector) return;
      if (event.key === "ArrowLeft" || event.key === "ArrowRight") {
        event.preventDefault();
        move(event.key === "ArrowLeft" ? -1 : 1);
      }
    });
    $(".path-selector").hidden = false;
  }
  preparePaths().catch(error => console.warn("Using the static airway preview.", error));

  let starting = false;
  async function launch() {
    if (starting) return;
    starting = true;
    $("#launch-panel").hidden = true;
    $("#load-panel").hidden = false;
    $("#runtime-state").textContent = "Loading";
    try {
      await import("./simulator.js?v=45");
    } catch (error) {
      $("#load-panel").hidden = true;
      $("#scene-error").hidden = false;
      $("#runtime-state").textContent = "Startup failed";
      $("#runtime-dot").className = "error";
      $("#error-message").textContent = location.protocol === "file:"
        ? "The simulator requires a web server. Open the GitHub Pages site or serve this directory locally."
        : "The browser could not load the simulation modules. Check the connection and retry.";
      $("#retry-sim").onclick = () => location.reload();
      console.error(error);
    }
  }
  $("#launch").addEventListener("click", () => {
    if (location.hash !== "#simulation") location.hash = "simulation";
    launch();
    $("#scene-stage").focus({ preventScroll: true });
  });
  function checkLink() {
    if (location.hash === "#simulation") launch();
  }
  window.addEventListener("hashchange", checkLink);
  checkLink();
})();
