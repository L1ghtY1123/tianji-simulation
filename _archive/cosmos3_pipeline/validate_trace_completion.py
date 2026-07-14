#!/usr/bin/env python3
"""Validate that every Tianji trace-replay environment completed its horizon.

This intentionally does not require task success.  A trace replay that reaches
all 218 steps is a valid experiment result even when RoboLab's task predicate
is false.
"""

from __future__ import annotations

import argparse
import ast
import json
import re
import struct
import sys
import zipfile
from pathlib import Path


TASK_DIR_NAME = "TianjiBananaInBowlTaskTraceReplay"
REQUIRED_NPZ_MEMBERS = (
    "raw_step.npy",
    "trace_idx.npy",
    "action.npy",
    "actual_arm_joint_pos.npy",
)
FATAL_PATTERNS = {
    "python_traceback": re.compile(r"Traceback \(most recent call last\):"),
    "torch_linalg": re.compile(r"torch\._C\._LinAlgError:"),
    "fatal_python": re.compile(r"Fatal Python error:"),
    "segmentation_fault": re.compile(r"Segmentation fault"),
    "core_dump": re.compile(r"Aborted \(core dumped\)"),
    "runner_terminated": re.compile(r"terminated with error", re.IGNORECASE),
}


def npy_shape(archive: zipfile.ZipFile, member: str) -> tuple[int, ...]:
    with archive.open(member) as stream:
        if stream.read(6) != bytes([0x93]) + b"NUMPY":
            raise ValueError(f"{member}: invalid NPY magic")
        version = stream.read(2)
        if len(version) != 2:
            raise ValueError(f"{member}: truncated NPY version")
        major, minor = version
        if major == 1:
            header_size = struct.unpack("<H", stream.read(2))[0]
        elif major in (2, 3):
            header_size = struct.unpack("<I", stream.read(4))[0]
        else:
            raise ValueError(f"{member}: unsupported NPY {major}.{minor}")
        encoding = "utf-8" if major == 3 else "latin1"
        header = ast.literal_eval(stream.read(header_size).decode(encoding).strip())
        shape = header.get("shape")
        if not isinstance(shape, tuple):
            raise ValueError(f"{member}: invalid NPY shape {shape!r}")
        return shape


def read_json(path: Path, errors: list[str]) -> dict | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # report malformed experiment metadata cleanly
        errors.append(f"cannot parse JSON {path}: {exc}")
        return None
    if not isinstance(value, dict):
        errors.append(f"expected JSON object in {path}")
        return None
    return value


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robolab-output", type=Path, required=True)
    parser.add_argument("--diagnostics-dir", type=Path, required=True)
    parser.add_argument("--run-log", type=Path, required=True)
    parser.add_argument("--num-envs", type=int, required=True)
    parser.add_argument("--expected-steps", type=int, default=218)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    errors: list[str] = []
    warnings: list[str] = []
    fatal_matches: list[dict[str, int | str]] = []
    env_reports: list[dict] = []

    if args.num_envs < 1:
        errors.append("num_envs must be positive")
    if args.expected_steps < 1:
        errors.append("expected_steps must be positive")

    if args.run_log.is_file():
        log_text = args.run_log.read_text(encoding="utf-8", errors="replace")
        for name, pattern in FATAL_PATTERNS.items():
            matches = list(pattern.finditer(log_text))
            if matches:
                first_line = log_text.count("\n", 0, matches[0].start()) + 1
                fatal_matches.append(
                    {"marker": name, "count": len(matches), "first_line": first_line}
                )
                errors.append(
                    f"fatal runner marker {name!r} found {len(matches)} time(s)"
                )
    else:
        errors.append(f"run log is missing: {args.run_log}")

    task_dir = args.robolab_output / TASK_DIR_NAME
    if not task_dir.is_dir():
        errors.append(f"RoboLab task output is missing: {task_dir}")

    for env_id in range(max(args.num_envs, 0)):
        env_errors: list[str] = []
        log_path = task_dir / f"log_0_env{env_id}.json"
        if env_id == 0 and not log_path.is_file():
            legacy = task_dir / "log_0.json"
            if legacy.is_file():
                log_path = legacy
                warnings.append(f"using legacy env-0 log name: {legacy.name}")
        log_data = None
        if not log_path.is_file():
            env_errors.append(f"missing task log: {log_path}")
        else:
            log_data = read_json(log_path, env_errors)
        if log_data is not None:
            expected_fields = {
                "run": 0,
                "env_id": env_id,
                "final_step": args.expected_steps,
            }
            for field, expected in expected_fields.items():
                if log_data.get(field) != expected:
                    env_errors.append(
                        f"{log_path.name}: {field}={log_data.get(field)!r}, "
                        f"expected {expected!r}"
                    )

        diag_name = "replay.npz" if env_id == 0 else f"replay_env{env_id}.npz"
        diag_path = args.diagnostics_dir / diag_name
        diag_shapes: dict[str, list[int]] = {}
        if not diag_path.is_file():
            env_errors.append(f"missing diagnostics: {diag_path}")
        else:
            try:
                with zipfile.ZipFile(diag_path) as archive:
                    bad_member = archive.testzip()
                    if bad_member:
                        env_errors.append(
                            f"{diag_path.name}: CRC failure in {bad_member}"
                        )
                    members = set(archive.namelist())
                    for member in REQUIRED_NPZ_MEMBERS:
                        if member not in members:
                            env_errors.append(
                                f"{diag_path.name}: missing array {member}"
                            )
                            continue
                        shape = npy_shape(archive, member)
                        diag_shapes[member.removesuffix(".npy")] = list(shape)
                        if not shape or shape[0] != args.expected_steps:
                            env_errors.append(
                                f"{diag_path.name}/{member}: shape={shape}, "
                                f"expected first dimension {args.expected_steps}"
                            )
            except Exception as exc:
                env_errors.append(f"cannot validate {diag_path}: {exc}")

        env_reports.append(
            {
                "env_id": env_id,
                "task_log": str(log_path),
                "diagnostics": str(diag_path),
                "diagnostic_shapes": diag_shapes,
                "errors": env_errors,
                "ok": not env_errors,
            }
        )
        errors.extend(f"env {env_id}: {message}" for message in env_errors)

    episode_path = args.robolab_output / "episode_results.jsonl"
    episode_rows: list[dict] = []
    if not episode_path.is_file():
        errors.append(f"episode result file is missing: {episode_path}")
    else:
        for line_number, line in enumerate(
            episode_path.read_text(encoding="utf-8", errors="replace").splitlines(), 1
        ):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except Exception as exc:
                errors.append(
                    f"cannot parse {episode_path.name} line {line_number}: {exc}"
                )
                continue
            if not isinstance(row, dict):
                errors.append(
                    f"{episode_path.name} line {line_number} is not a JSON object"
                )
                continue
            episode_rows.append(row)

        by_env: dict[int, list[dict]] = {}
        for row in episode_rows:
            env_id = row.get("env_id")
            if isinstance(env_id, int):
                by_env.setdefault(env_id, []).append(row)
            else:
                errors.append(f"episode result has invalid env_id: {env_id!r}")
        expected_envs = set(range(max(args.num_envs, 0)))
        if set(by_env) != expected_envs:
            errors.append(
                f"episode result env coverage={sorted(by_env)}, "
                f"expected={sorted(expected_envs)}"
            )
        for env_id in sorted(by_env):
            rows = by_env[env_id]
            if len(rows) != 1:
                errors.append(
                    f"episode results contain {len(rows)} rows for env {env_id}; expected 1"
                )
            for row in rows:
                if row.get("run") != 0:
                    errors.append(
                        f"episode env {env_id}: run={row.get('run')!r}, expected 0"
                    )
                if row.get("episode_step") != args.expected_steps:
                    errors.append(
                        f"episode env {env_id}: episode_step="
                        f"{row.get('episode_step')!r}, expected {args.expected_steps}"
                    )

    result = {
        "ok": not errors,
        "expected_steps": args.expected_steps,
        "num_envs": args.num_envs,
        "robolab_output": str(args.robolab_output),
        "diagnostics_dir": str(args.diagnostics_dir),
        "run_log": str(args.run_log),
        "fatal_matches": fatal_matches,
        "episode_result_count": len(episode_rows),
        "environments": env_reports,
        "warnings": warnings,
        "errors": errors,
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        f"completion validation: {'PASS' if result['ok'] else 'FAIL'} "
        f"({args.num_envs} envs, expected {args.expected_steps} steps)"
    )
    if errors:
        for error in errors:
            print(f"  - {error}", file=sys.stderr)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
