// Short taps are discrete. Hold to repeat on the simulation clock so that
// input speed is independent of the operating system's keyboard repeat rate.
export function bindKeys(windowElement, actions) {
  const keys = new Map();
  const shortcuts = new Map();
  const caps = new Map([...windowElement.querySelectorAll("[data-key]")].map(el => [el.dataset.key, el]));
  const stage = windowElement.querySelector("#scene-stage");
  let shiftHeld = false;
  const bind = (letter, action, repeat = false) => shortcuts.set(letter, { action, repeat });
  for (const [dial, letters] of [[actions.proximal, "wasd"], [actions.distal, "ijkl"]]) {
    const steps = [[0, -1], [-1, 0], [0, 1], [1, 0]];
    steps.forEach(([dx, dy], index) => {
      bind(letters[index], fine => {
        const step = fine ? .02 : .08;
        dial.set(dial.vector.x + dx * step, dial.vector.y + dy * step);
      }, true);
    });
  }
  for (const [key, sign] of [["arrowup", 1], ["arrowdown", -1]]) {
    bind(key, (fine, held) => actions.feed(sign * (fine ? .5 : 1), held), true);
  }
  const keyName = key => key === "q" ? "arrowdown" : key === "e" ? "arrowup" : key;
  bind("p", actions.pause);
  bind("r", actions.reset);
  bind("g", actions.guide);
  bind("f", actions.wall);
  bind("h", actions.hint);
  bind("c", () => {
    actions.proximal.set(0, 0);
    actions.distal.set(0, 0);
  });

  // Ensure clicking or dragging the 3D scene moves focus off <select> / links so
  // keyboard shortcuts immediately work, even if OrbitControls handles the canvas.
  stage?.addEventListener("pointerdown", () => {
    if (document.activeElement !== stage) stage.focus({ preventScroll: true });
  }, { capture: true });

  function release(key) {
    keys.delete(key);
    caps.get(key)?.classList.remove("held");
  }
  function clear() {
    shiftHeld = false;
    for (const key of keys.keys()) release(key);
  }
  function allowed(target) {
    if (!actions.enabled() || document.hidden || document.querySelector("dialog[open]")) return false;
    const node = target && typeof target.closest === "function" ? target : document.body;
    if (node.closest("select, textarea, input:not([type=range]), [contenteditable]")) return false;
    if (node !== document.body && !windowElement.contains(node) && !node.closest('a[href="#simulation"]')) return false;
    const rect = stage.getBoundingClientRect();
    return rect.top < innerHeight - 50 && rect.bottom > 100;
  }

  document.addEventListener("keydown", event => {
    if (event.key === "Shift") {
      shiftHeld = true;
      return;
    }
    if (event.isComposing || event.altKey || event.ctrlKey || event.metaKey) {
      clear();
      return;
    }
    shiftHeld = event.shiftKey;
    const raw = event.key.toLowerCase();
    // Keep native scrubbing and page scrolling when the simulator is unfocused.
    if (raw.startsWith("arrow") && !windowElement.contains(event.target)) return;
    if (raw.startsWith("arrow") && event.target.id === "preview-position") return;
    const key = keyName(raw);
    const binding = shortcuts.get(key);
    if (!binding || event.defaultPrevented || !allowed(event.target)) return;
    event.preventDefault();
    if (event.repeat || keys.has(key)) return;
    if (key === "arrowup") release("arrowdown");
    if (key === "arrowdown") release("arrowup");
    keys.set(key, { ...binding, wait: .28 });
    caps.get(key)?.classList.add("held");
    binding.action(shiftHeld);
  });
  document.addEventListener("keyup", event => {
    if (event.key === "Shift") {
      shiftHeld = false;
      return;
    }
    shiftHeld = event.shiftKey;
    release(keyName(event.key.toLowerCase()));
  });
  window.addEventListener("blur", clear);
  document.addEventListener("visibilitychange", clear);
  document.addEventListener("focusin", clear);
  return {
    clear,
    tick(dt) {
      if (!keys.size) return;
      if (!allowed(document.activeElement)) return clear();
      for (const [key, held] of keys) {
        if (!held.repeat) continue;
        held.wait -= dt;
        if (held.wait <= 0) {
          const feed = key.startsWith("arrow") && !shiftHeld;
          held.action(shiftHeld, true);
          // Catch up by at most one extra millimetre on a slow frame.
          if (feed && held.wait <= -.035) {
            held.action(shiftHeld, true);
            held.wait += .035;
          }
          held.wait = Math.max(0, held.wait + (feed ? .035 : .065));
        }
      }
    },
  };
}
