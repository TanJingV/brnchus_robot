// Keyup stops repetition. The two dial commands persist until the next edit.
// Resolve keyboard positions even when an input method reports "Process".
const aliases = { q: "arrowdown", e: "arrowup", 8: "w", 4: "a", 2: "s", 6: "d" };
const steering = new Set("wasdijkl");
function command(event) {
  const code = event.code || "";
  let key = event.key.toLowerCase();
  if (/^Key[A-Z]$/.test(code)) key = code.slice(3).toLowerCase();
  if (/^(Digit|Numpad)[8426]$/.test(code)) key = code.at(-1);
  return aliases[key] ?? key;
}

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
      bind(letters[index], (fine, held) => dial.nudge(dx, dy, fine, held), true);
    });
  }
  for (const [key, sign] of [["arrowup", 1], ["arrowdown", -1]]) {
    bind(key, (fine, held) => actions.feed(sign * (fine ? .5 : 1), held), true);
  }
  bind("p", actions.pause);
  bind("r", actions.reset);
  bind("g", actions.guide);
  bind("f", actions.wall);
  bind("h", actions.hint);
  bind("b", actions.lock);
  bind("c", actions.center);

  stage.addEventListener("pointerdown", () => {
    if (document.activeElement !== stage) stage.focus({ preventScroll: true });
  }, { capture: true });

  function release(key) {
    keys.delete(key);
    caps.get(key)?.classList.remove("held");
  }
  function clearSteering() {
    for (const key of steering) release(key);
  }
  function clear() {
    shiftHeld = false;
    for (const key of keys.keys()) release(key);
  }
  function allowed(target) {
    if (!actions.enabled() || document.hidden || document.querySelector("dialog[open]")) return false;
    const node = target && typeof target.closest === "function" ? target : document.body;
    if (node.closest("textarea, input:not([type=range]), [contenteditable], select:not(#sim-path)")) return false;
    if (node !== document.body && !windowElement.contains(node) && !node.closest('a[href="#simulation"]')) return false;
    const rect = stage.getBoundingClientRect();
    return rect.top < innerHeight - 50 && rect.bottom > 100;
  }

  document.addEventListener("keydown", event => {
    if (event.key === "Shift") {
      shiftHeld = true;
      return;
    }
    if (event.altKey || event.ctrlKey || event.metaKey) {
      clear();
      return;
    }
    const target = event.target;
    const key = command(event);
    const binding = shortcuts.get(key);
    if (!binding || event.defaultPrevented || !allowed(target)) return;
    // Keep native path selection, preview scrubbing and page scrolling.
    if (key.startsWith("arrow") && event.key.startsWith("Arrow") && (!windowElement.contains(target) ||
        target.id === "sim-path" || target.id === "preview-position")) return;
    if (event.isComposing && !/^(Key[A-Z]|(?:Digit|Numpad)[8426])$/.test(event.code)) return;
    if (target.id === "sim-path") {
      if (!steering.has(key) && key !== "g") return;
      stage.focus({ preventScroll: true });
    }
    event.preventDefault();
    if (event.repeat) return;
    shiftHeld = event.shiftKey;
    // Aliases share one repeat timer but release independently.
    const source = event.code || key;
    if (keys.has(key)) {
      keys.get(key).sources.add(source);
      return;
    }
    if (key === "arrowup") release("arrowdown");
    if (key === "arrowdown") release("arrowup");
    keys.set(key, { ...binding, wait: .28, sources: new Set([source]) });
    caps.get(key)?.classList.add("held");
    binding.action(shiftHeld, false);
  });
  document.addEventListener("keyup", event => {
    shiftHeld = event.key !== "Shift" && event.shiftKey;
    const source = event.code || command(event);
    for (const [key, held] of keys) {
      if (held.sources.delete(source) && !held.sources.size) release(key);
    }
  });
  window.addEventListener("blur", clear);
  document.addEventListener("visibilitychange", clear);
  document.addEventListener("focusin", clear);
  return {
    clear, clearSteering,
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
