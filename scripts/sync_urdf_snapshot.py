#!/usr/bin/env python3
"""Refresh assets/marvin_urdf/ from the live URDF in tianji_base.

The MuJoCo twin prefers the public model in the selected tianji_base checkout.
This git-tracked portable snapshot supports standalone installations where
that checkout is absent. Refresh it when updating the canonical robot model.

    python3 scripts/sync_urdf_snapshot.py [--source /path/to/combined.urdf]

Layout preserves relative and package:// references next to the URDF.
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
from marvin.project_paths import MARVIN_MODEL_RESOURCE, resolve_tianji_base_root
# ==================== SDK_CUROBO 修改结束 ====================

SNAPSHOT_DIR = os.path.join(REPO_ROOT, "assets", "marvin_urdf")
DEFAULT_SOURCE = str(
    resolve_tianji_base_root() / MARVIN_MODEL_RESOURCE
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
        if ref.startswith("package://"):
            rel = ref[len("package://"):]
            search_roots = (os.path.dirname(src_dir), src_dir)
        else:
            rel = os.path.normpath(ref)
            if os.path.isabs(rel) or rel == ".." or rel.startswith(".." + os.sep):
                sys.exit(f"snapshot mesh must stay inside the source directory: {ref}")
            search_roots = (src_dir,)
        for base in search_roots:
            src_mesh = os.path.join(base, rel)
            if os.path.exists(src_mesh):
                break
        else:
            sys.exit(f"mesh not found for {ref} (searched next to {src_urdf})")
        counts[copy_if_changed(src_mesh, os.path.join(SNAPSHOT_DIR, rel))] += 1

    urdf_state = copy_if_changed(src_urdf, os.path.join(SNAPSHOT_DIR, "marvin_with_grippers.urdf"))
    print(f"snapshot at {SNAPSHOT_DIR}")
    print(f"  urdf: {urdf_state}   meshes: {counts['new']} new, "
          f"{counts['updated']} updated, {counts['unchanged']} unchanged ({len(refs)} referenced)")
    if urdf_state != "unchanged" or counts["new"] or counts["updated"]:
        print("  -> review with `git diff assets/marvin_urdf` and commit the change")


if __name__ == "__main__":
    main()
