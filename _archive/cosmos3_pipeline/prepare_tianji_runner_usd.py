#!/usr/bin/env python3
"""Prepare a runner-only Tianji USD without modifying the selected source.

Already-flat assets such as ``Marvin_M6_Robotiq_RDT2.usd`` keep every existing
prim, schema, joint, drive and mimic property unchanged.  If RoboLab camera
prims are missing, only the two TCP/camera branches and main camera are copied
from the camera donor; a semantic before/after snapshot rejects any change to
an existing source prim.

The older nested-gripper asset still needs the separately audited structural
compatibility conversion because IsaacLab cannot load its nested articulation.
The selected source USD itself is always read-only.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


TOOLS = Path("/home/xuan/Projects/__runner/tianji_asset_diagnostic")
USD_CORE = TOOLS / "usd_core"
BUILDER = TOOLS / "build_tianji_camera_compat_usd.py"
FOLLOWER_DRIVE_TOOL = TOOLS / "remove_tianji_follower_drives.py"
DEFAULT_CAMERA_DONOR = Path(__file__).resolve().parent / "Marvin_M6_Robotiq.usd"

for path in (TOOLS, USD_CORE):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from pxr import Sdf, Usd, UsdGeom  # noqa: E402

import build_tianji_camera_compat_usd as compat  # noqa: E402


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def run_tool(arguments: list[str]) -> None:
    completed = subprocess.run(
        [sys.executable, *arguments],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    if completed.stdout:
        print(completed.stdout, end="" if completed.stdout.endswith("\n") else "\n")
    if completed.returncode:
        raise RuntimeError(
            f"USD preparation tool failed with exit code {completed.returncode}: "
            f"{arguments[0]}"
        )


def matrix_max_abs_diff(left, right) -> float:
    return max(
        abs(float(left[row][column]) - float(right[row][column]))
        for row in range(4)
        for column in range(4)
    )


def stable_value(value):
    if isinstance(value, dict):
        return {
            str(key): stable_value(item)
            for key, item in sorted(value.items(), key=lambda pair: str(pair[0]))
        }
    if isinstance(value, (list, tuple)):
        return [stable_value(item) for item in value]
    return {"type": type(value).__name__, "text": str(value)}


def prim_payload(prim: Usd.Prim) -> dict:
    properties = {}
    for prop in prim.GetProperties():
        record = {
            "metadata": {
                key: stable_value(value)
                for key, value in sorted(prop.GetAllMetadata().items())
            }
        }
        if isinstance(prop, Usd.Attribute):
            record.update(
                {
                    "kind": "attribute",
                    "type_name": str(prop.GetTypeName()),
                    "default": stable_value(prop.Get()),
                    "connections": [str(path) for path in prop.GetConnections()],
                    "time_samples": {
                        str(time): stable_value(prop.Get(time))
                        for time in prop.GetTimeSamples()
                    },
                }
            )
        else:
            record.update(
                {
                    "kind": "relationship",
                    "targets": [str(path) for path in prop.GetTargets()],
                }
            )
        properties[prop.GetName()] = record
    return {
        "type_name": prim.GetTypeName(),
        "applied_schemas": list(prim.GetAppliedSchemas()),
        "metadata": {
            key: stable_value(value)
            for key, value in sorted(prim.GetAllMetadata().items())
        },
        "properties": properties,
    }


def payload_digest(records: dict[str, dict]) -> str:
    text = json.dumps(records, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def inject_camera_bundle(source: Path, donor: Path, output: Path) -> dict:
    """Copy only canonical TCP/camera prims into a flat camera-less asset."""

    if not donor.is_file():
        raise FileNotFoundError(f"camera donor USD is missing: {donor}")
    if source.resolve() == donor.resolve():
        raise RuntimeError("camera donor cannot repair itself")

    shutil.copyfile(source, output)
    donor_stage = Usd.Stage.Open(str(donor), Usd.Stage.LoadAll)
    target_stage = Usd.Stage.Open(str(output), Usd.Stage.LoadAll)
    if donor_stage is None or target_stage is None:
        raise RuntimeError("unable to open source or camera donor USD")

    source_payloads = {
        str(prim.GetPath()): prim_payload(prim) for prim in target_stage.TraverseAll()
    }
    source_paths = set(source_payloads)

    donor_layer = donor_stage.GetRootLayer()
    target_layer = target_stage.GetRootLayer()
    copied_tcp: list[str] = []
    copied_cameras: list[str] = []
    removed_nested_grippers: list[str] = []

    wrist_tcp_paths = tuple(path.GetParentPath() for path in compat.CAMERAS[:2])
    for tcp_path in wrist_tcp_paths:
        if not target_stage.GetPrimAtPath(tcp_path):
            if not Sdf.CopySpec(donor_layer, tcp_path, target_layer, tcp_path):
                raise RuntimeError(f"failed to copy camera TCP prim: {tcp_path}")
            copied_tcp.append(str(tcp_path))

    # CopySpec on a TCP subtree also brings the donor's nested Robotiq.  The
    # selected flat asset already owns its grippers at the articulation root.
    for nested_path, _flat_path in compat.MOVES:
        if target_stage.GetPrimAtPath(nested_path):
            if str(nested_path) in source_paths:
                raise RuntimeError(
                    f"refusing to remove a prim that existed in the selected source: {nested_path}"
                )
            if not target_stage.RemovePrim(nested_path):
                raise RuntimeError(f"failed to remove donor gripper: {nested_path}")
            removed_nested_grippers.append(str(nested_path))

    for camera_path in compat.CAMERAS:
        prim = target_stage.GetPrimAtPath(camera_path)
        if not prim or not prim.IsA(UsdGeom.Camera):
            if not target_stage.GetPrimAtPath(camera_path.GetParentPath()):
                raise RuntimeError(
                    f"camera parent is missing after TCP injection: "
                    f"{camera_path.GetParentPath()}"
                )
            if not Sdf.CopySpec(
                donor_layer, camera_path, target_layer, camera_path
            ):
                raise RuntimeError(f"failed to copy camera prim: {camera_path}")
            copied_cameras.append(str(camera_path))

    target_stage.GetRootLayer().Save()
    target_stage = None

    checked = Usd.Stage.Open(str(output), Usd.Stage.LoadAll)
    if checked is None:
        raise RuntimeError("unable to reopen camera-enriched USD")
    validation = compat.validate(checked)
    if not validation["ok"]:
        raise RuntimeError(
            "camera-enriched topology is invalid: "
            + json.dumps(validation["errors"], ensure_ascii=False)
        )

    checked_payloads = {}
    missing_source_prims = []
    for path in sorted(source_paths):
        prim = checked.GetPrimAtPath(path)
        if not prim:
            missing_source_prims.append(path)
        else:
            checked_payloads[path] = prim_payload(prim)
    changed_source_prims = [
        path
        for path in sorted(source_paths)
        if path in checked_payloads and checked_payloads[path] != source_payloads[path]
    ]
    if missing_source_prims or changed_source_prims:
        raise RuntimeError(
            "camera injection changed existing source prim payloads: "
            + json.dumps(
                {
                    "missing": missing_source_prims,
                    "changed": changed_source_prims,
                },
                ensure_ascii=False,
            )
        )

    donor_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    target_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    camera_world_max_abs_diff = {}
    for camera_path in compat.CAMERAS:
        donor_camera = donor_stage.GetPrimAtPath(camera_path)
        target_camera = checked.GetPrimAtPath(camera_path)
        if not donor_camera or not target_camera:
            raise RuntimeError(f"camera injection is incomplete: {camera_path}")
        camera_world_max_abs_diff[str(camera_path)] = matrix_max_abs_diff(
            donor_cache.GetLocalToWorldTransform(donor_camera),
            target_cache.GetLocalToWorldTransform(target_camera),
        )
    if max(camera_world_max_abs_diff.values(), default=0.0) != 0.0:
        raise RuntimeError(
            "camera donor and target world transforms differ: "
            + json.dumps(camera_world_max_abs_diff, ensure_ascii=False)
        )
    checked = None
    donor_stage = None
    os.chmod(output, 0o664)
    return {
        "source": str(source),
        "source_sha256": sha256(source),
        "camera_donor": str(donor),
        "camera_donor_sha256": sha256(donor),
        "output": str(output),
        "output_sha256": sha256(output),
        "copied_tcp_prims": copied_tcp,
        "copied_camera_prims": copied_cameras,
        "removed_nested_donor_grippers": removed_nested_grippers,
        "camera_world_max_abs_diff": camera_world_max_abs_diff,
        "existing_source_prim_count": len(source_paths),
        "existing_source_payload_sha256_before": payload_digest(source_payloads),
        "existing_source_payload_sha256_after": payload_digest(checked_payloads),
        "existing_source_prim_payloads_unchanged": True,
        "missing_source_prims": missing_source_prims,
        "changed_source_prims": changed_source_prims,
        "validation": validation,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    source = args.source.resolve()
    output = args.output.resolve()
    report = args.report.resolve()
    if not source.is_file() or source.stat().st_size == 0:
        raise FileNotFoundError(source)
    if source == output:
        raise ValueError("output must differ from source")
    for dependency in (BUILDER, FOLLOWER_DRIVE_TOOL):
        if not dependency.is_file():
            raise FileNotFoundError(f"required USD tool is missing: {dependency}")

    output.parent.mkdir(parents=True, exist_ok=True)
    report.parent.mkdir(parents=True, exist_ok=True)

    source_stage = Usd.Stage.Open(str(source), Usd.Stage.LoadAll)
    if source_stage is None:
        raise RuntimeError(f"unable to open USD: {source}")
    has_nested_left = bool(source_stage.GetPrimAtPath(compat.MOVES[0][0]))
    has_flat_left = bool(source_stage.GetPrimAtPath(compat.MOVES[0][1]))
    missing_cameras = [
        str(path)
        for path in compat.CAMERAS
        if not source_stage.GetPrimAtPath(path)
        or not source_stage.GetPrimAtPath(path).IsA(UsdGeom.Camera)
    ]
    source_stage = None

    with tempfile.TemporaryDirectory(
        prefix=f".{output.stem}.prepare.", dir=output.parent
    ) as temp_name:
        temp_dir = Path(temp_name)
        flat_usd = temp_dir / "flat.usd"
        builder_report = temp_dir / "flat.report.json"
        follower_report = temp_dir / "follower.report.json"
        camera_injection_data = None
        follower_data = None
        builder_data = None
        validation = None
        pipeline: list[str] = []

        if has_nested_left:
            if missing_cameras:
                raise RuntimeError(
                    "nested Tianji USD is missing canonical RoboLab cameras: "
                    + ", ".join(missing_cameras)
                )
            run_tool(
                [
                    str(BUILDER),
                    "--source",
                    str(source),
                    "--output",
                    str(flat_usd),
                    "--camera-lens-scale",
                    "1",
                    "--report",
                    str(builder_report),
                ]
            )
            topology_mode = "flattened_nested_grippers"
            follower_source = flat_usd
            follower_builder_report: list[str] = [
                "--builder-report",
                str(builder_report),
            ]
            run_tool(
                [
                    str(FOLLOWER_DRIVE_TOOL),
                    "--source",
                    str(follower_source),
                    "--output",
                    str(output),
                    *follower_builder_report,
                    "--report",
                    str(follower_report),
                ]
            )
            follower_data = json.loads(
                follower_report.read_text(encoding="utf-8")
            )
            builder_data = json.loads(builder_report.read_text(encoding="utf-8"))
            validation = follower_data["validation"]
            pipeline = [
                "flatten nested grippers with camera lens scale 1 and no mimic normalization",
                "remove duplicate follower angular drives required by this nested source format",
            ]
        elif has_flat_left:
            if missing_cameras:
                camera_injection_data = inject_camera_bundle(
                    source, DEFAULT_CAMERA_DONOR, output
                )
                topology_mode = "already_flat_with_donor_tcp_and_cameras"
                validation = camera_injection_data["validation"]
                pipeline = [
                    "copy the flat source byte-for-byte",
                    "add donor TCP/camera prims only; preserve every existing source prim and physics property",
                ]
            else:
                topology_mode = "already_flat"
                shutil.copyfile(source, output)
                checked = Usd.Stage.Open(str(output), Usd.Stage.LoadAll)
                if checked is None:
                    raise RuntimeError("unable to reopen copied flat USD")
                validation = compat.validate(checked)
                checked = None
                if not validation["ok"]:
                    raise RuntimeError(
                        "flat source topology is invalid: "
                        + json.dumps(validation["errors"], ensure_ascii=False)
                    )
                os.chmod(output, 0o664)
                pipeline = [
                    "copy the already-flat source byte-for-byte; no model properties changed"
                ]
        else:
            raise RuntimeError(
                "unsupported Tianji USD: expected a nested or flattened "
                "CosmosFrankaRobotiq_L prim"
            )
        if validation is None:
            raise RuntimeError("USD preparation did not produce a validation result")
        result = {
            "source": str(source),
            "source_sha256": sha256(source),
            "output": str(output),
            "output_sha256": sha256(output),
            "topology_mode": topology_mode,
            "pipeline": pipeline,
            "builder_report": builder_data,
            "camera_injection_report": camera_injection_data,
            "follower_drive_report": follower_data,
            "flat_source_physics_policy": (
                "preserve all existing prims, schemas, joint properties, drives, and mimic payload"
                if has_flat_left
                else None
            ),
            "validation": validation,
        }
        report.write_text(
            json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        os.chmod(output, 0o664)
        os.chmod(report, 0o664)
        print(
            json.dumps(
                {
                    "source": result["source"],
                    "source_sha256": result["source_sha256"],
                    "output": result["output"],
                    "output_sha256": result["output_sha256"],
                    "topology_mode": topology_mode,
                    "validation_ok": result["validation"]["ok"],
                },
                ensure_ascii=False,
                indent=2,
            )
        )


if __name__ == "__main__":
    main()
