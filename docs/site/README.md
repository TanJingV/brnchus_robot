# BronchoTwin project website

[Project page](https://tanjingv.github.io/brnchus_robot/) · [Launch the MuJoCo simulation](https://tanjingv.github.io/brnchus_robot/#simulation)

The GitHub Pages workflow publishes `docs/site/`. To preview the checked-in site from the repository root, run the following command and open <http://localhost:8765/>.

```powershell
python -m http.server 8765 --bind 127.0.0.1 --directory docs/site
```

Use HTTP or HTTPS so the browser can load ES modules, JSON, mesh files and WebAssembly. The checked-in browser model is ready to serve.

## Exploring the project

- Select one of 65 projected paths on the overview, or step between paths with the arrows. The lengths refer to the original three-dimensional centerlines. The simplified projections in `assets/paths.json` share the view of `assets/airway.webp`, rendered from `sim/part/bronchus.stl`. The overview and 3D path selectors stay in sync. The centerlines in `assets/routes3d.json` are the 65 paths in their original order, in airway-local millimetres. The viewer transforms them with the simulated pipe pose and mesh offset.
- Choose any of the seven experiment recordings to stream it. The video player has native controls, previous and next buttons, and Escape to close. The figures can be opened and enlarged to full resolution.
- Opening `#simulation` or choosing **Launch simulator** loads the engine and models. The demo needs WebGL 2 and downloads about 20 MB with stream decompression on first launch. It suspends when out of view, in a background tab, or behind a dialog. A manual pause persists when the view returns.
- Drag a compass or use its letter keys. With a compass focused, press Space or Home to center it. With the 3D scene focused, use Left / Right and Page Up / Page Down to orbit, plus and minus to zoom, or Home to restore the tip view. The airway starts visible, with contact enabled. Its toggle controls both the surface and collision boundary.
- Preview path moves a virtual camera along a smoothed centerline. The robot is held still. Scrub through the path, switch to the tip view or resume steering. The distance to the target is the straight-line tip-to-endpoint distance. Previewing a path does not demonstrate that the robot can traverse it.
- The browser runs a manually controlled MuJoCo scene. Research figures and recorded experiments are separate. The paper's adaptation and path summaries include simulated data.

## MuJoCo model v1.0.0

[Native model and verification](../../mujoco_desktop_system_v1/) · [Download the ZIP](https://github.com/TanJingV/brnchus_robot/releases/download/mujoco-model-v1.0.0/mujoco_desktop_system_v1-model-1.0.0.zip)

The public v1 model contains the original 0.2 ms desktop MJCF and eight STL meshes. The website builds on the native rod, 34 guide joints, 44 sleeve couplings, channel tip and 42,512-triangle collision mesh. Choose **Optics** for a close view of the 6 mm tip. The exterior airway is hidden in that view only. The simulation and tip camera keep running.

Run `python docs/site/build_web_sim.py` from the repository root to verify the native files and regenerate the browser scene. Run `python docs/site/pack_meshes.py` afterward. The builder leaves the original model unchanged. For interactive use it fixes the two breathing axes, shortens the solver budget, sets a 2 ms step, adjusts the feed servo and steering armature, and omits the unused link mesh and duplicate airway rendering. JavaScript handles the guide and follower approximation. This is a manual simulation with different numerical settings from the desktop application.

## Manual steering and contact

Click the scene. Press ↑ to advance or ↓ to retract in 1 mm steps. Hold to repeat, or hold Shift for 0.5 mm steps. E and Q remain available for advance and retraction. WASD bends the proximal segment and IJKL bends the distal segment. Shift also makes steering finer. C centers both dials, P pauses or resumes the current mode, and R resets the model. Held keys release on focus loss.

Try advancing to about 80 mm and tapping A or D four times before the first fork. Continue with ↑. If a slider move stops at the wall, steer to try the remaining distance. A new feed key takes over close to the actual insertion. If the tip is already in the other branch, back out before changing direction.

The slider shows the requested feed alongside the measured feed. MuJoCo handles contact against the simplified flex surface. The browser also checks 64 envelopes covering the shaft, transition, steering cylinders and the entire 6 mm optical shell against the detailed airway mesh at every 2 ms physics step. Each cylinder is covered by overlapping spheres. A spatial grid and cached clearances limit the number of triangle queries.

For this browser demo the steering hinges use 0.000012 kg·m² of armature for numerical stability. When a step would overlap the visible wall, the demo uses a contact Jacobian to adjust the bend of unconstrained joints. It checks the swept motion of the whole scope again after each adjustment. This correction leaves the insertion axis fixed. If no safe correction is found, the viewer restores a checked pose and limits forward feed. A turn briefly retries the remaining slider target. A blocked withdrawal can restore an earlier pose from the same insertion.

Turning the airway off allows free-space practice. Turning it back on restores the last airway pose. These browser aids do not establish physical reachability or measure tissue deformation. They leave the desktop model and recorded experiments unchanged.

## Runtime assets

The XML in `sim/bronchoscope_web.xml` requires the relative mesh files under `sim/`. Keep the references in `MODEL_ASSETS` in sync. The airway surface is loaded separately. The directory also contains the MuJoCo runtime, Three.js 0.181.0 (MIT), and the Latin variable build of Manrope from @fontsource-variable/manrope 6.0.0 (OFL). The import map resolves locally. Keep the licenses with the vendored files.

The single-threaded [MuJoCo 4.2.0](vendor/README.md) runtime uses the browser model with a 2 ms timestep. The [BronchTwin desktop project](https://github.com/TanJingV/bronchtwin/tree/e52acfa12c6e1c21600a5962871800aacafcd222) supplies the [synthetic mucosa texture](https://github.com/TanJingV/bronchtwin/blob/e52acfa12c6e1c21600a5962871800aacafcd222/blender_live/assets/airway_mucosa_albedo.png) and the workbench screenshot. The browser approximates the desktop lighting in a separate WebGL pass. Its square 70° camera sits 1 mm behind the tip. The custom desktop physics engine, CT tools, learned controllers and device interfaces remain separate.

Run `python docs/site/pack_meshes.py` after changing the meshes, then use `python docs/site/pack_meshes.py --check` to compare all seven decoded files with their sources. When changing the pack version, update `ASSET_VERSION` and pass the matching `--version`. Browsers without gzip stream decompression fetch the individual files.

Before publishing, check the root and the direct simulation link at desktop and phone widths. Test the path picker, video and figure dialogs, keyboard and touch steering, insertion, pause, reset, the airway boundary and module-load failure recovery.
