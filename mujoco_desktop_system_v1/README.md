# BronchoTwin MuJoCo model v1.0.0

[Open the interactive model](https://tanjingv.github.io/brnchus_robot/#simulation) · [Download the standalone ZIP](https://github.com/TanJingV/brnchus_robot/releases/download/mujoco-model-v1.0.0/mujoco_desktop_system_v1-model-1.0.0.zip)

This is the simulation model from `mujoco_desktop_system_v1`. Open `meshes/cable_robot_bronch_final_seg2.xml` with its adjacent `assets/` folder intact. The XML and all eight STL files retain the original bytes. The manifest lists their SHA-256 digests. The desktop application's profile pointer was removed from the standalone manifest.

The robot has two tendon-driven steering sections, six tendon actuators and a 577 mm feed axis. The model includes the native flexible rod, a six-link transition, 44 sleeve continuity tendons, a 6 mm channel tip, and separate airway meshes for rendering (151,060 triangles) and contact (42,512 triangles).

## Load and verify

From this directory, run the following commands in a Python environment with MuJoCo. The verification script loads the home keyframe and runs 100 physics steps without opening a window or connecting to hardware.

```sh
python -m pip install mujoco==4.0.1
python verify_model.py
```

To inspect the model yourself, run the example from the same directory.

```python
import mujoco

model = mujoco.MjModel.from_xml_path("meshes/cable_robot_bronch_final_seg2.xml")
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, 0)
mujoco.mj_forward(model, data)
print(data.site("tip_center").xpos)  # world position in metres
```

## Scope

The native scene uses a 0.2 ms time step. The original desktop platform used its own MuJoCo 4.0.0 build. Opening the MJCF alone does not run the application's controllers, guide switching, breathing driver, calibration or navigation. This model release omits desktop binaries, device interfaces, learned weights and experimental data.

The website runs a [browser adaptation](https://github.com/TanJingV/brnchus_robot/tree/main/docs/site) with a stationary airway, a 2 ms step, retuned feed and steering dynamics, and additional geometric checks. It is intended for manual exploration. See the project page for the experimental recordings.

The continuum discretization and tendon routing draw on [OpenCR MuJoCo](https://github.com/ContinuumRoboticsLab/opencr-mujoco).
