# Portable Project Paths Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make both repositories run from `/home/guangyu/projects` and remain portable across future home-directory moves.

**Architecture:** Resolve `tianji_base` from the repositories' current filesystem locations, with `TIANJI_BASE_ROOT` and `TIANJI_SDK_ROOT` as overrides. Rebase serialized cuRobo model paths at SDK load time while preserving the already-generated collision spheres.

**Tech Stack:** Python 3, pathlib/os.path, Bash, pytest, cuRobo YAML.

## Global Constraints

- `tianji_base` and `tianji-simulation` are sibling directories.
- Do not regenerate collision spheres when the URDF SHA256 is unchanged.
- Keep full-line `==================== SDK_CUROBO` markers around code changes.
- Historical design/plan documents remain unchanged.

---

### Task 1: Rebase cuRobo YAML paths at load time

**Files:**
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/curobo_robot_config.py`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/robot_config/marvin_gui_dual.yml`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/tests/test_build_dual_robot_model.py`

**Interfaces:**
- Consumes: the bundled combined YAML.
- Produces: `rebase_robot_asset_paths(config, project_root)` and A/B configs whose URDF paths point at the active checkout.

- [ ] Add a test loading a config containing `/home/cgy/...` and assert the returned copy points at `PROJECT_ROOT` without mutating the input.
- [ ] Run that test and confirm it fails because no rebasing function exists.
- [ ] Implement the rebasing helper and call it from the bundled YAML loader.
- [ ] Update the serialized YAML paths to `/home/guangyu/projects/tianji_base` without altering spheres.
- [ ] Run the focused test and full `SDK_curobo/tests` suite.

### Task 2: Make simulation service and launch paths location-derived

**Files:**
- Modify: `/home/cgy/projects/tianji-simulation/marvin/curobo_service.py`
- Modify: `/home/cgy/projects/tianji-simulation/scripts/run_digital_twin.py`
- Modify: `/home/cgy/projects/tianji-simulation/scripts/sim_console_docker.sh`
- Modify: `/home/cgy/projects/tianji-simulation/test/test_curobo_service.py`

**Interfaces:**
- Consumes: repository location and optional `TIANJI_BASE_ROOT`.
- Produces: default sibling `tianji_base` path and a Docker mount using the same resolved path.

- [ ] Add tests asserting the service default equals the sibling repository and the shell script contains no user-specific home path.
- [ ] Run the focused tests and confirm the old hard-coded defaults fail them.
- [ ] Implement a sibling-root helper, reuse it in the launcher, and compute the Bash default from `BASH_SOURCE`.
- [ ] Run service tests, `py_compile`, `--help`, and `bash -n`.

### Task 3: Remove legacy `/home/jason/tianji_base` runtime defaults

**Files:**
- Modify: `/home/cgy/projects/tianji-simulation/marvin/twin/mujoco_bridge.py`
- Modify: `/home/cgy/projects/tianji-simulation/scripts/sync_urdf_snapshot.py`
- Modify: `/home/cgy/projects/tianji-simulation/scripts/pickplace_demo.py`
- Modify: `/home/cgy/projects/tianji-simulation/test/test_twin_with_sdk.py`
- Modify: `/home/cgy/projects/tianji-simulation/README.md`

**Interfaces:**
- Consumes: sibling layout plus `TIANJI_BASE_ROOT`/`TIANJI_SDK_ROOT` overrides.
- Produces: portable live-URDF and vendor-SDK defaults.

- [ ] Add a static regression test that rejects `/home/cgy` and `/home/jason/tianji_base` in runtime files.
- [ ] Run it and confirm the current runtime files fail.
- [ ] Replace legacy defaults with location-derived paths and update active README examples.
- [ ] Run the regression test and relevant simulation tests.

### Task 4: Final migration verification

**Files:**
- Verify all modified production and test files.

**Interfaces:**
- Consumes: both updated repositories.
- Produces: evidence that the remote layout is supported without old runtime path dependencies.

- [ ] Run all `SDK_curobo` tests and simulation cuRobo/path tests.
- [ ] Run Python compilation, shell syntax, launch `--help`, YAML hash/path checks, and `git diff --check` in both repositories.
- [ ] Scan runtime files for `/home/cgy`, `/home/jason/tianji_base`, and the obsolete SDK directory.
- [ ] Review final diffs and report any environment-only limitation separately.
