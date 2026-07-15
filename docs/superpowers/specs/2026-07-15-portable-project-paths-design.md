# Portable Project Paths Design

## Goal

Allow `tianji_base` and `tianji-simulation` to run as sibling repositories
under `/home/guangyu/projects` without retaining runtime dependencies on the
old `/home/cgy` or `/home/jason` home directories.

## Design

Runtime paths are resolved from each repository's own file location. The
environment variables `TIANJI_BASE_ROOT` and `TIANJI_SDK_ROOT` remain explicit
overrides. With the repositories installed as siblings, the automatic default
resolves to `<projects>/tianji_base`, including
`/home/guangyu/projects/tianji_base` on the remote machine.

The generated cuRobo YAML keeps the existing collision spheres because the
URDF content hash is unchanged. Its serialized source, `urdf_path`, and
`asset_root_path` are updated for the remote deployment. The SDK loader also
rebases these two runtime fields to the current `tianji_base` checkout, so a
future directory move does not require regenerating collision spheres.

The Docker console computes the sibling `tianji_base` path from the location
of `sim_console_docker.sh`, while still accepting `TIANJI_BASE_ROOT`. Digital
twin utilities that previously defaulted to `/home/jason/tianji_base` use the
same sibling resolution.

Historical design and implementation documents are retained as records. Only
runtime code, active configuration, tests, and current README instructions are
updated.

## Error handling and verification

Missing repositories or required files fail with the resolved absolute path
in the error. Regression tests assert that loaded cuRobo configurations use
the current checkout, shell defaults are location-derived, and runtime code
contains no `/home/cgy` or `/home/jason/tianji_base` dependency. Existing SDK,
service, syntax, and launch-help checks must continue to pass.
