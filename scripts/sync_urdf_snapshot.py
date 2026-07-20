#!/usr/bin/env python3
"""Refresh assets/marvin_urdf/ from the live URDF in tianji_base.

The MuJoCo twin backend loads assets/marvin_urdf/marvin_with_grippers.urdf (a
frozen, git-tracked snapshot) so that tianji_base regenerating its URDF can
never silently change sim behavior. Run this script when you *want* to pull
the current tianji_base model in; review the git diff; commit.

    python3 scripts/sync_urdf_snapshot.py [--source /path/to/combined.urdf]

Layout mirrors the package:// references so the loader's resolver needs no
special cases: assets/marvin_urdf/<package name>/meshes/*.STL next to the URDF.
"""

import argparse
import hashlib
import os
import shutil
import sys
import xml.etree.ElementTree as ET

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
# ==================== SDK_CUROBO 修改开始：快照源默认定位同级 tianji_base ====================
from marvin.project_paths import resolve_tianji_base_root
# ==================== SDK_CUROBO 修改结束 ====================

SNAPSHOT_DIR = os.path.join(REPO_ROOT, "assets", "marvin_urdf")
DEFAULT_SOURCE = str(
    resolve_tianji_base_root() / "grippers" / "marvin_with_grippers.urdf"
)


def sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def copy_if_changed(src, dst):
    """Copy src -> dst; return 'new' | 'updated' | 'unchanged'."""
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    if not os.path.exists(dst):
        shutil.copy2(src, dst)
        return "new"
    if sha(src) != sha(dst):
        shutil.copy2(src, dst)
        return "updated"
    return "unchanged"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default=DEFAULT_SOURCE)
    args = ap.parse_args()

    src_urdf = os.path.abspath(args.source)
    src_dir = os.path.dirname(src_urdf)
    if not os.path.exists(src_urdf):
        sys.exit(f"source URDF not found: {src_urdf}")

    counts = {"new": 0, "updated": 0, "unchanged": 0}
    root = ET.parse(src_urdf).getroot()
    refs = sorted({m.get("filename") for m in root.iter("mesh") if m.get("filename")})
    for ref in refs:
        if not ref.startswith("package://"):
            sys.exit(f"unexpected non-package mesh reference: {ref}")
        rel = ref[len("package://"):]
        for base in (os.path.dirname(src_dir), src_dir):
            src_mesh = os.path.join(base, rel)
            if os.path.exists(src_mesh):
                break
        else:
            sys.exit(f"mesh not found for {ref} (searched next to {src_urdf})")
        counts[copy_if_changed(src_mesh, os.path.join(SNAPSHOT_DIR, rel))] += 1

    urdf_state = copy_if_changed(src_urdf, os.path.join(SNAPSHOT_DIR, os.path.basename(src_urdf)))
    print(f"snapshot at {SNAPSHOT_DIR}")
    print(f"  urdf: {urdf_state}   meshes: {counts['new']} new, "
          f"{counts['updated']} updated, {counts['unchanged']} unchanged ({len(refs)} referenced)")
    if urdf_state != "unchanged" or counts["new"] or counts["updated"]:
        print("  -> review with `git diff assets/marvin_urdf` and commit the change")


if __name__ == "__main__":
    main()
