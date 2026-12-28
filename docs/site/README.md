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
- The browser starts in manual MuJoCo mode. Optional bend assist uses kinematics for path exploration. Research figures and recorded experiments are separate. The paper's adaptation and path summaries include simulated data.

## MuJoCo model v1.0.0

[Native model and verification](../../mujoco_desktop_system_v1/) · [Download the ZIP](https://github.com/TanJingV/brnchus_robot/releases/download/mujoco-model-v1.0.0/mujoco_desktop_system_v1-model-1.0.0.zip)

The public v1 model contains the original 0.2 ms desktop MJCF and eight STL meshes. The website builds on the native rod, 34 guide joints, 44 sleeve couplings, channel tip and 42,512-triangle collision mesh. Choose **Optics** for a close view of the 6 mm tip. The exterior airway is hidden in that view only. The simulation and tip camera keep running.

Run `python docs/site/build_web_sim.py` from the repository root to verify the native files and regenerate the browser scene. Run `python docs/site/pack_meshes.py` afterward. The builder leaves the original model unchanged. For interactive use it fixes the two breathing axes, shortens the solver budget, sets a 2 ms step, adjusts the feed servo and steering armature, and omits the unused link mesh and duplicate airway rendering. The browser also refines the passive shaft as described below. JavaScript handles the guide and follower approximation.

## Manual steering and contact

Select a path and click the scene. Press ↑ to advance or ↓ to retract in 1 mm steps. Hold to repeat, or hold Shift for 0.5 mm steps and finer steering. E and Q also control feed. WASD bends the proximal segment and IJKL bends the distal segment. For an alternative to WASD use 8, 4, 2 and 6 (up, left, down and right) on the number row or numeric keypad. Steering from the path selector returns focus to the scene. Arrow keys on the selector still select paths.

In manual mode a tap adds 2° on one axis, or 0.5° with Shift. Holding a key repeats, and releasing it keeps the bend command while you advance or withdraw. The dial marks a retained command as **HELD**. Press B or choose **Lock bends** to prevent accidental edits to both dials. B unlocks without changing the commands. C unlocks and centers both dials, P pauses or resumes and R resets. Changing mode or toggling the airway releases the lock. The commanded bend can differ from the actual bend during contact. The wall guard stays active while locked. Losing focus stops repeat input.

The gold ring projects a point about 12 mm ahead on the selected centerline into the tip camera. A chevron indicates the direction near the screen edge. Press H to hide the cue. It never actuates the scope. A projected point can be behind a wall. Check the lumen before advancing. The cue disappears if you stray far from the route, the reference falls behind the camera or you approach the endpoint.

Try steering before the first fork, around 80 mm of insertion. Tap A or D four times and continue with ↑. The slider shows requested feed alongside actual insertion. If the tip stops, steer to retry a pending slider move or back out a few millimetres before turning. Turning the airway off allows free-space practice. Turning it back on restores the last airway pose.

For the browser model, each of six long passive links near the steering section is split into five shorter links. This gives 58 passive joints while preserving the shaft length and 3.5 mm outside diameter. Lower spring, damping and follower gains make it easier to bend at a fork. The sleeve and optical shell remain rigid. Their neighboring hinges allow up to 0.52 rad per axis. The browser uses normal-only contact with zero friction and a 0.06 mm margin. The settings are simulation choices, without experimental calibration.

MuJoCo handles contact against the simplified flex surface. At each 2 ms dynamics step, 88 collision envelopes cover the shaft, transition, steering sections and 6 mm optical shell. The browser checks their swept motion against the detailed airway mesh. When a step would overlap the wall, a contact Jacobian adjusts the free joints with the insertion axis held fixed. If the correction fails, the viewer restores a checked pose and limits feed. A blocked withdrawal can restore an earlier pose from the same insertion.

## Optional bend assist

Choose a path, focus the scene and press G. Hold ↑ to advance or ↓ to withdraw. WASD and IJKL now trim the bend. C clears the trim. If a trim is rejected, the dials return to the last accepted values. On a blocked withdrawal the viewer can reduce trim and recheck the movement. Switching modes or selecting another path while assisted resets the scope. The camera-only preview leaves it stationary.

Bend assist fits the actual joint chain to a smoothed route by inverse kinematics. It replaces tendon dynamics during assisted movement. The motor plot and dynamic contact count are hidden in this mode. An insertion increment of at most 0.4 mm is checked against the wall before acceptance. The distance readout uses the actual tip site and the original endpoint. “Within 5 mm” is a navigation tolerance. Several endpoints lie close to a blind wall.

The wall starts rigid. While assisted, press F to allow local mesh displacement of at most 0.15 mm. This can be enabled where a narrow branch stops the scope. The wall guard checks the displaced surface, and the visual surface follows it. Each step starts from the rest mesh and retains only displacement needed by the current sweep. Turning flexibility off resets the scope. The setting is illustrative and does not measure tissue compliance or establish physical reachability. The native model and recorded experiments stay unchanged.

The 65 precomputed steering references in `assets/guide.json` preserve the original route endpoints. To rebuild these references after a route or mesh change, run `python docs/site/build_guide.py` with NumPy, SciPy and Open3D installed. This optional preprocessing minimizes curvature and proximity to the wall, including samples along straight links. The runtime guard still checks the full scope.

## Runtime assets

The XML in `sim/bronchoscope_web.xml` requires the relative mesh files under `sim/`. Keep the references in `MODEL_ASSETS` in sync. The airway surface is loaded separately. The directory also contains the MuJoCo runtime, Three.js 0.181.0 (MIT), and the Latin variable build of Manrope from @fontsource-variable/manrope 6.0.0 (OFL). The import map resolves locally. Keep the licenses with the vendored files.

The single-threaded [MuJoCo 4.2.0](vendor/README.md) runtime uses the browser model with a 2 ms timestep. The [BronchTwin desktop project](https://github.com/TanJingV/bronchtwin/tree/e52acfa12c6e1c21600a5962871800aacafcd222) supplies the [synthetic mucosa texture](https://github.com/TanJingV/bronchtwin/blob/e52acfa12c6e1c21600a5962871800aacafcd222/blender_live/assets/airway_mucosa_albedo.png) and the workbench screenshot. The browser approximates the desktop lighting in a separate WebGL pass. Its square 70° camera sits 1 mm behind the tip. The custom desktop physics engine, CT tools, learned controllers and device interfaces remain separate.

Run `python docs/site/pack_meshes.py` after changing the meshes, then use `python docs/site/pack_meshes.py --check` to compare all seven decoded files with their sources. When changing the pack version, update `ASSET_VERSION` and pass the matching `--version`. Browsers without gzip stream decompression fetch the individual files.

Before publishing, check the root and the direct simulation link at desktop and phone widths. Test the path picker, video and figure dialogs, keyboard and touch steering, insertion, pause, reset, the airway boundary and module-load failure recovery.
