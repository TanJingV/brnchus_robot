"""Stage the v1 model for the interactive browser demo, leaving the release untouched."""

import hashlib
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "mujoco_desktop_system_v1" / "meshes"
SIM = Path(__file__).resolve().parent / "sim"


def stage():
    manifest = json.loads((SOURCE / "model_manifest.json").read_text(encoding="utf-8"))
    model = SOURCE / manifest["model"]
    assets = {item["path"]: item["sha256"] for item in manifest["assets"]}
    for name, digest in {**assets, model.name: manifest["model_sha256"]}.items():
        path = (SOURCE / name).resolve()
        if not path.is_relative_to(SOURCE) or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Unverified model file: {name}")

    tree = ET.parse(model)
    root = tree.getroot()
    root.set("model", "bronchoscope_v1_browser")
    # The interactive view shares one thread with WebGL. Keep the v1 rod,
    # sleeve tendons, transition joints, collision surface and channel tip.
    root.find("option").attrib.update(timestep="0.002", iterations="20", tolerance="1e-6")
    # Three.js renders the original visual airway. The unreferenced link
    # mesh remains in the native download but takes no browser bandwidth.
    asset = root.find("asset")
    for name in ("visual_mesh", "lian"):
        asset.remove(asset.find(f"mesh[@name='{name}']"))
    pipe = root.find(".//body[@name='pipe']")
    pipe.remove(pipe.find("geom[@name='bronchial_visual']"))
    # Keep the phantom stationary to match the static visual mesh and paths.
    for joint in list(pipe.findall("joint")):
        if joint.get("name", "").startswith("lung_breath_"):
            pipe.remove(joint)

    drive = root.find("./actuator/general[@name='act_slid_M']")
    drive.attrib.update(gainprm="25000", biasprm="0 -25000 -220", forcerange="-500 500")
    for joint in root.findall(".//worldbody//joint"):
        if joint.get("name", "").startswith(("section_1_joint_", "section_2_joint_")):
            joint.set("armature", "0.000012")
    for node in [*asset.findall("mesh"), *root.iter("flexcomp")]:
        name = node.get("file")
        if name:
            if name not in assets:
                raise ValueError(f"Unlisted asset: {name}")
            target = Path(name).name
            if node.tag == "flexcomp":
                target = "part/" + target
            node.set("file", target)
            (SIM / target).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(SOURCE / name, SIM / target)
    shutil.copyfile(SOURCE / "assets/bronchus.stl", SIM / "part/bronchus.stl")
    ET.indent(tree, space="  ")
    xml = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    (SIM / "bronchoscope_web.xml").write_bytes(xml + b"\n")
    print(f"Web scene staged from verified MuJoCo model {manifest['version']}")


if __name__ == "__main__":
    stage()
