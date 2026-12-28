"""Check the standalone model files and step the native scene without a viewer."""

import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np


def main():
    meshes = Path(__file__).resolve().parent / "meshes"
    manifest = json.loads((meshes / "model_manifest.json").read_text(encoding="utf-8"))
    files = {item["path"]: item["sha256"] for item in manifest["assets"]}
    files[manifest["model"]] = manifest["model_sha256"]
    for name, expected in files.items():
        path = (meshes / name).resolve()
        if not path.is_relative_to(meshes) or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Asset verification failed for {name}")

    model = mujoco.MjModel.from_xml_path(str(meshes / manifest["model"]))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.site("tip_center").xpos, [0.2200102, 0.00293, 1.09464], atol=1e-7)
    np.testing.assert_allclose(model.opt.timestep, 0.0002)
    if (model.nu, model.ntendon, model.nflex, model.neq) != (7, 50, 2, 34):
        raise ValueError("Unexpected v1 model structure")
    mujoco.mj_step(model, data, nstep=100)
    np.testing.assert_allclose(data.time, 0.02)
    if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
        raise ValueError("Non-finite state after stepping")
    print(f"v{manifest['version']} verified with MuJoCo {mujoco.__version__}. "
          f"{len(files)} files checked, 100 steps completed.")


if __name__ == "__main__":
    main()
