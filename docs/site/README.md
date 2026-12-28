# BronchoTwin project website

[Project page](https://tanjingv.github.io/brnchus_robot/) · [Launch the MuJoCo simulation](https://tanjingv.github.io/brnchus_robot/#simulation)

The GitHub Pages workflow publishes `docs/site/`. To preview the checked-in site from the repository root, run the following command and open <http://localhost:8765/>.

```powershell
python -m http.server 8765 --bind 127.0.0.1 --directory docs/site
```

Use HTTP or HTTPS so the browser can load ES modules, JSON, mesh files and WebAssembly. The existing build scripts are for updating staged assets when the desktop source changes. They are unnecessary for serving the current website.

## Exploring the project

- Select one of 65 projected paths on the overview, or step between paths with the arrows. The lengths refer to the original three-dimensional centerlines. The simplified projections in `assets/paths.json` share the view of `assets/airway.webp`, rendered from `sim/part/bronchus.stl`. The overview and 3D path selectors stay in sync. The centerlines in `assets/routes3d.json` are the 65 paths in their original order, in airway-local millimetres. The viewer transforms them with the simulated pipe pose and mesh offset.
- Choose any of the seven experiment recordings to stream it. The video player has native controls, previous and next buttons, and Escape to close. The figures can be opened and enlarged to full resolution.
- Opening `#simulation` or choosing **Launch simulator** loads the engine and models. The demo needs WebGL 2 and downloads about 20 MB with stream decompression on first launch. It suspends when out of view, in a background tab, or behind a dialog. A manual pause persists when the view returns.
- Drag a compass or use its arrow keys. Hold Shift for smaller steps and press Space or Home to center. Move the insertion slider to advance or retract. Focus the 3D scene to use arrows for orbit, plus and minus for zoom, or Home to restore the tip view. The airway starts visible, with contact enabled. Its toggle controls both the surface and collision boundary.
- Preview path moves a virtual camera along a smoothed centerline. The robot is held still. Scrub through the path, switch to the tip view or resume steering. The distance to the target is the straight-line tip-to-endpoint distance. Previewing a path does not demonstrate that the robot can traverse it.
- The browser runs a manually controlled MuJoCo scene. Research figures and recorded experiments are separate. The paper's adaptation and path summaries include simulated data.

## Manual steering and contact

Focus the 3D scene. Use WASD for the proximal dial, IJKL for the distal dial, Q to retract, and E to advance. Hold Shift for finer steps. C centers both dials, P pauses or resumes the current mode, and R resets the model. The arrow keys still operate the selected dial or camera. Keys release on focus loss.

The slider shows the requested feed alongside the measured feed. MuJoCo handles contact against the simplified flex surface. The browser also checks the positions of 59 visible shaft, joint and tip cylinders against the detailed airway mesh at every 2 ms physics step. Each cylinder is covered by overlapping spheres. A spatial grid and cached clearances limit the number of triangle queries.

When a motion would cross the wall, the demo rejects that step and reduces tendon drive. If withdrawal is blocked, the viewer can return to a previously checked, shallower insertion pose. Press Q to back out, steer and press E to try again. Turning the airway off is a free-space exercise. Turning it back on restores the previous airway pose. These safeguards assist exploration and do not establish physical reachability or measure tissue deformation.

## Runtime assets

The XML in `sim/bronchoscope_web.xml` requires the relative mesh files under `sim/`. Keep the references in `MODEL_ASSETS` in sync. The airway surface is loaded separately. The directory also contains the MuJoCo runtime, Three.js 0.181.0 (MIT), and the Latin variable build of Manrope from @fontsource-variable/manrope 6.0.0 (OFL). The import map resolves locally. Keep the licenses with the vendored files.

The single-threaded [MuJoCo 4.2.0](vendor/README.md) runtime uses the browser model with a 2 ms timestep. The [BronchTwin desktop project](https://github.com/TanJingV/bronchtwin/tree/e52acfa12c6e1c21600a5962871800aacafcd222) supplies the [synthetic mucosa texture](https://github.com/TanJingV/bronchtwin/blob/e52acfa12c6e1c21600a5962871800aacafcd222/blender_live/assets/airway_mucosa_albedo.png) and the workbench screenshot. The browser approximates the desktop lighting in a separate WebGL pass. Its square 70° camera sits 1 mm behind the tip. The custom desktop physics engine, CT tools, learned controllers and device interfaces remain separate.

Run `python docs/site/pack_meshes.py` after changing the meshes, then use `python docs/site/pack_meshes.py --check` to compare all seven decoded files with their sources. When changing the pack version, update `ASSET_VERSION` and pass the matching `--version`. Browsers without gzip stream decompression fetch the individual files.

Before publishing, check the root and the direct simulation link at desktop and phone widths. Test the path picker, video and figure dialogs, keyboard and touch steering, insertion, pause, reset, the airway boundary and module-load failure recovery.
