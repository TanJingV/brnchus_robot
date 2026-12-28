"""Stage the v1 model for the interactive browser demo, leaving the release untouched."""

import copy
import hashlib
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "mujoco_desktop_system_v1" / "meshes"
SIM = Path(__file__).resolve().parent / "sim"


def refine_shaft(root):
    # The last six 21.67 mm spans are long compared with a bronchial bend.
    # Split each into five ball-jointed links, preserving mass, outer radius,
    # guide position and the original rod anchors. The metal coupler stays rigid.
    for index in range(23, 29):
        body = root.find(f".//body[@name='cable_stiffB_{index}']")
        child = body.find("body")
        body.remove(child)
        step = float(child.get("pos").split()[0]) / 5
        child.set("pos", f"{step:.10g} 0 0")
        for geom in body.findall("geom"):
            geom.set("pos", f"{step / 2:.10g} 0 0")
            geom.set("size", f"0.00175 {step / 2:.10g}")
            geom.set("mass", str(float(geom.get("mass", "0")) / 5))
        template = copy.deepcopy(body)
        for part in range(1, 5):
            link = copy.deepcopy(template)
            link.set("pos", f"{step:.10g} 0 0")
            for node in link.iter():
                node.set("name", f"{node.get('name')}_sub{part}")
            body.append(link)
            body = link
        body.append(child)

    for joint in root.iter("joint"):
        name = joint.get("name", "")
        if not name.startswith("cable_stiffJ_"):
            continue
        segment = name.split("_")[2]
        if segment.isdigit() and int(segment) < 21:
            continue
        long_link = segment in ("21", "22")
        joint.attrib.update(stiffness="0.55" if long_link else "0.24",
                            damping="0.085" if long_link else "0.033",
                            armature="0.0016" if long_link else "0.00024",
                            range="0 0.60")
    for node in [root.find(".//flexcomp/contact"), *root.iter("geom")]:
        if node.get("contype") == "1" and node.get("condim") == "1":
            # Normal contact only. Use a thin buffer to avoid premature
            # simultaneous contacts at a fork. The surface guard stays active.
            node.attrib.update(margin="0.00006", friction="0 0 0")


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

    refine_shaft(root)
    drive = root.find("./actuator/general[@name='act_slid_M']")
    drive.attrib.update(gainprm="25000", biasprm="0 -25000 -220", forcerange="-500 500")
    for joint in root.findall(".//worldbody//joint"):
        if joint.get("name", "").startswith(("section_1_joint_", "section_2_joint_")):
            joint.set("armature", "0.000012")
            # Longer neighbouring rigid links concentrate angular change at
            # the two sleeve ends and just behind the objective.
            if joint.get("name")[:-2] in ("section_1_joint_11", "section_2_joint_0", "section_2_joint_11"):
                joint.attrib.update(range="-0.52 0.52", stiffness="0.042")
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
