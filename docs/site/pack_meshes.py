"""Bundle the browser scene's STL files. Run again after changing any mesh."""

import argparse
import gzip
import json
from pathlib import Path
import xml.etree.ElementTree as ET


SITE = Path(__file__).resolve().parent
SIM = SITE / "sim"
OUTPUT = SITE / "assets" / "meshes.bin"


def scene_files():
    root = ET.parse(SIM / "bronchoscope_web.xml").getroot()
    entries = [*root.findall("./asset/mesh"), *root.iter("flexcomp")]
    files = {}
    for name in [*(node.get("file") for node in entries), "part/bronchus.stl"]:
        if not name or name == "lian.STL" or name in files:
            continue
        path = (SIM / name).resolve()
        if not path.is_relative_to(SIM) or path.suffix.lower() != ".stl":
            raise ValueError(f"Invalid scene mesh path: {name}")
        files[name] = path.read_bytes()
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", default="42", help="Match ASSET_VERSION in simulator.js")
    parser.add_argument("--check", action="store_true", help="Verify the existing pack without writing")
    args = parser.parse_args()
    files = scene_files()
    header = {"version": args.version, "meshes": [[name, len(data)] for name, data in files.items()]}
    # One line of UTF-8 JSON followed by the unmodified bytes in index order.
    index = json.dumps(header, separators=(",", ":")).encode() + b"\n"
    raw = b"".join([index, *files.values()])
    if not args.check:
        compressed = gzip.compress(raw, compresslevel=6, mtime=0)
        if gzip.decompress(compressed) != raw:
            raise ValueError("Mesh compression failed the round-trip check")
        OUTPUT.write_bytes(compressed)
    if gzip.decompress(OUTPUT.read_bytes()) != raw:
        raise SystemExit("Mesh pack is stale. Rebuild with pack_meshes.py.")
    print(f"{len(files)} meshes, {len(raw)-len(index):,} bytes -> {OUTPUT.stat().st_size:,} bytes")


if __name__ == "__main__":
    main()
