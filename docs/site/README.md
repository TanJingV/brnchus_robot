# BronchoTwin project website

[Project page](https://tanjingv.github.io/brnchus_robot/) · [Launch the MuJoCo simulation](https://tanjingv.github.io/brnchus_robot/#simulation)

The GitHub Pages workflow publishes `docs/site/`. To preview the checked-in site from the repository root, run the following command and open <http://localhost:8765/>.

```powershell
python -m http.server 8765 --bind 127.0.0.1 --directory docs/site
```

Use HTTP or HTTPS so the browser can load ES modules, JSON, mesh files and WebAssembly. The existing build scripts are for updating staged assets when the desktop source changes. They are unnecessary for serving the current website.

## Exploring the project

- Select one of 65 projected paths on the overview, or step between paths with the arrows. The lengths refer to the original three-dimensional centerlines. The simplified projections in `assets/paths.json` share the view of `assets/airway.webp`, rendered from `sim/part/bronchus.stl`. The illustration and path selector do not command the simulator.
- Choose a recording to stream it. The video player has native controls, previous and next buttons, and Escape to close. The figures can be opened and enlarged to full resolution.
- Opening `#simulation` or choosing **Launch simulator** loads the engine and models. The demo needs WebGL 2 and downloads about 48 MB on first launch. It suspends when out of view, in a background tab, or behind a dialog. A manual pause persists when the view returns.
- Drag a compass or use its arrow keys. Hold Shift for smaller steps and press Space or Home to center. Move the insertion slider to advance or retract. Focus the 3D scene to use arrows for orbit, plus and minus for zoom, or Home to restore the tip view. The airway toggle controls both the visible surface and collision boundary.
- The browser runs a manually controlled MuJoCo scene. Research figures and recorded experiments are separate. The paper's adaptation and path summaries include simulated data.

## Runtime assets

The XML in `sim/bronchoscope_web.xml` requires the relative mesh files under `sim/`. Keep the references in `MODEL_ASSETS` in sync. The airway surface is loaded separately. The directory also contains the MuJoCo runtime, Three.js 0.181.0 (MIT), and the Latin variable build of Manrope from @fontsource-variable/manrope 6.0.0 (OFL). The import map resolves locally. Keep the licenses with the vendored files.

Before publishing, check the root and the direct simulation link at desktop and phone widths. Test the path picker, video and figure dialogs, keyboard and touch steering, insertion, pause, reset, the airway boundary and module-load failure recovery.
