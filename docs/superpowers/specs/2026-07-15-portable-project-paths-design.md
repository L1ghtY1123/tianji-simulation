# Portable Project Paths Design

## Goal

Allow `tianji_base` and `tianji-simulation` to run as sibling repositories
under any parent directory without depending on a Linux username or a
project-local virtual environment for the normal simulation workflow.

## Design

Runtime paths are resolved from each repository's own file location. The
environment variables `TIANJI_BASE_ROOT` and `TIANJI_SDK_ROOT` remain explicit
overrides. With sibling repositories, the automatic default is
`<parent>/tianji_base`.

The generated cuRobo YAML keeps the existing collision spheres because the
URDF content hash is unchanged. Its serialized source, `urdf_path`, and
`asset_root_path` are repository-relative. The SDK loader rebases these two
fields to the current `tianji_base` checkout before creating either arm's
planner, so moving or regenerating the model cannot reintroduce a user path.

The primary console launcher is `scripts/sim_console_conda.sh`. It requires an
active Conda environment and delegates to the isolated simulation launcher.
That launcher mounts the active Conda environment read-only, runs the latest
sibling `tianji_base/marvin_web.py` at `172.30.0.2`, and fixes the simulated
robot and planner gateway at `172.30.0.1`. The internal Docker network prevents
the simulation console from reaching the real robot LAN. Proxy bypass settings
keep cuRobo HTTP calls on that bridge.

Historical design and implementation documents are retained as records. Only
runtime code, active configuration, tests, and current README instructions are
updated.

## Error handling and verification

Missing repositories, inactive Conda environments, or missing Python modules
fail before Web startup with a precise error. Regression tests assert that
serialized YAML has no absolute paths, loaded configs use the current checkout,
shell defaults are location-derived, and runtime code contains no user-home
dependency. Existing SDK, service, syntax, and launch-help checks must pass.
