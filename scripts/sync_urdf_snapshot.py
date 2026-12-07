#!/usr/bin/env python3
"""Maintain the simulator-owned URDF and meshes offline."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[1]
SNAPSHOT_DIR = REPO_ROOT / "assets/marvin_urdf"


def model_files(source):
    yield source, SNAPSHOT_DIR / "marvin_with_grippers.urdf"
    refs = {mesh.attrib["filename"] for mesh in ET.parse(source).iter("mesh")}
    for ref in sorted(refs):
        relative = Path(ref.removeprefix("package://"))
        if relative.is_absolute() or ".." in relative.parts or not relative.parts:
            raise ValueError(f"Invalid relative mesh path: {ref}")
        roots = (source.parent.parent, source.parent) if ref.startswith("package://") else (source.parent,)
        mesh = next((root / relative for root in roots if (root / relative).is_file()), None)
        if mesh is None:
            raise FileNotFoundError(f"Mesh {ref} referenced by {source} is missing")
        yield mesh, SNAPSHOT_DIR / relative


def digest(path):
    data = path.read_bytes()
    if path.suffix.lower() in {".urdf", ".obj", ".mtl", ".dae"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).digest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, help="Source URDF file (default: the selected reference Base checkout)")
    parser.add_argument("--check", action="store_true", help="Report differences without writing files")
    args = parser.parse_args()
    source = args.source
    if source is None:
        base = Path(os.environ.get("TIANJI_BASE_ROOT") or REPO_ROOT.parent / "tianji_base")
        source = (base / "extensions/models/marvin-model/resources"
                  / "Marvin_M6_RAG100P_description/Marvin_M6_RAG100P_relpath.urdf")
    source = source.expanduser().resolve()
    files = list(model_files(source))
    differences = [(src, dst) for src, dst in files if not dst.is_file() or digest(src) != digest(dst)]
    for src, dst in differences:
        print(dst.relative_to(SNAPSHOT_DIR))
        if not args.check:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
    print(f"Checked URDF and {len(files) - 1} meshes. " +
          (f"Differences: {len(differences)}." if args.check else f"Updated: {len(differences)}."))
    return int(args.check and bool(differences))


if __name__ == "__main__":
    sys.exit(main())
