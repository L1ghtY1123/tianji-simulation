"""Offline compatibility tests for the simulation-owned cuRobo launcher."""

import ast
import os
from pathlib import Path
import subprocess
from types import SimpleNamespace


SIMULATION_ROOT = Path(__file__).resolve().parents[1]
RUNNER_PATH = SIMULATION_ROOT / "scripts" / "run_digital_twin.py"


# ==================== SDK_CUROBO 修改开始：默认 tianji_base 跟随同级仓库而不是用户名 ====================
def test_tianji_base_root_resolver_uses_sibling_and_allows_override():
    import marvin.curobo_service as service_module

    assert hasattr(service_module, "resolve_tianji_base_root")
    simulation_root = Path(service_module.__file__).resolve().parents[1]
    sibling_root = simulation_root.parent / "tianji_base"

    assert service_module.resolve_tianji_base_root(
        environ={},
        simulation_root=simulation_root,
    ) == sibling_root.resolve()
    assert service_module.resolve_tianji_base_root(
        environ={"TIANJI_BASE_ROOT": "/opt/marvin/tianji_base"},
        simulation_root=simulation_root,
    ) == Path("/opt/marvin/tianji_base")
    assert service_module.resolve_tianji_base_root(
        environ={"TIANJI_SDK_ROOT": "/opt/legacy/tianji_base"},
        simulation_root=simulation_root,
    ) == Path("/opt/legacy/tianji_base")
    assert service_module.resolve_tianji_base_root(
        environ={
            "TIANJI_BASE_ROOT": "/opt/preferred/tianji_base",
            "TIANJI_SDK_ROOT": "/opt/legacy/tianji_base",
        },
        simulation_root=simulation_root,
    ) == Path("/opt/preferred/tianji_base")
    assert service_module.resolve_tianji_base_root(
        environ={},
        simulation_root=Path("/srv/team/projects/tianji-simulation"),
    ) == Path("/srv/team/projects/tianji_base")
# ==================== SDK_CUROBO 修改结束 ====================


# ========================================
# MODIFICATION START: verify tabletop and physical object collision mapping
# ========================================
def test_pickplace_curobo_scene_contains_tabletop_and_physical_object():
    from marvin import scenes
    from marvin.curobo_scene import (
        build_curobo_scene_model,
        collision_cache_for_scene,
    )

    scene_model = build_curobo_scene_model("pickplace")
    cuboids = scene_model["cuboid"]

    assert set(cuboids) == {"scene_tabletop", "scene_object"}
    slab = cuboids["scene_tabletop"]
    assert slab["dims"] == [
        2.0 * scenes.TABLE_HALF[0],
        2.0 * scenes.TABLE_HALF[1],
        scenes.TABLE_THICK,
    ]
    assert slab["pose"] == [
        scenes.TABLE_CENTER[0],
        scenes.TABLE_CENTER[1],
        scenes.TABLE_TOP_Z - scenes.TABLE_THICK / 2.0,
        1.0,
        0.0,
        0.0,
        0.0,
    ]
    assert cuboids["scene_object"]["dims"] == [
        scenes.CUBE_SIZE,
        scenes.CUBE_SIZE,
        scenes.CUBE_SIZE,
    ]
    assert collision_cache_for_scene(scene_model) == {"cuboid": 3}


def test_none_scene_has_no_external_collision_model():
    from marvin.curobo_scene import (
        build_curobo_scene_model,
        collision_cache_for_scene,
    )

    assert build_curobo_scene_model("none") is None
    assert collision_cache_for_scene(None) is None
# ========================================
# MODIFICATION END: verify tabletop and physical object collision mapping
# ========================================


# ========================================
# MODIFICATION START: SDK_CUROBO canonical simulation delegation
# ========================================
def test_simulation_reexports_stable_canonical_service_and_scene():
    import marvin.curobo_scene as simulation_scene
    import marvin.curobo_service as simulation_service
    import SDK_curobo.curobo_scene as canonical_scene
    import SDK_curobo.curobo_service as canonical_service

    assert simulation_scene.build_curobo_scene_model is (
        canonical_scene.build_curobo_scene_model
    )
    assert simulation_scene.collision_cache_for_scene is (
        canonical_scene.collision_cache_for_scene
    )
    for name in (
        "PlannerRegistry",
        "handle_plan_request",
        "_handler_type",
        "serve",
        "main",
    ):
        assert getattr(simulation_service, name) is getattr(
            canonical_service,
            name,
        )


def test_simulation_canonical_service_dispatches_axis_linear_contract():
    import marvin.curobo_service as simulation_service
    from SDK_curobo.contracts import PlanAxisLinearRequest, TrajectoryResult

    class FakeToolApi:
        def __init__(self):
            self.request = None

        def plan_axis_linear(self, request):
            self.request = request
            return TrajectoryResult.create(
                # ========================================
                # MODIFICATION START: satisfy current source-trajectory contract
                # ========================================
                curobo_points_deg=[
                    [float(index)] * 7 for index in range(6)
                ],
                curobo_sample_dt_s=0.02,
                # ========================================
                # MODIFICATION END: satisfy current source-trajectory contract
                # ========================================
                points_deg=[[float(index)] * 7 for index in range(6)],
                joint_names=[f"joint_{index}" for index in range(7)],
                sample_dt_s=0.02,
                planning_time_s=0.01,
                position_error_m=0.0,
                rotation_error_rad=0.0,
            )

        def plan_to_pose(self, request):
            raise AssertionError("axis-linear dispatch must not call plan_to_pose")

        def solve_ik(self, request):
            raise AssertionError("axis-linear dispatch must not call solve_ik")

        # ========================================
        # MODIFICATION START: implement the canonical planner facade contract
        # ========================================
        def validate_trajectory(self, request):
            raise AssertionError(
                "axis-linear dispatch must not call validate_trajectory"
            )
        # ========================================
        # MODIFICATION END: implement the canonical planner facade contract
        # ========================================

        def health(self):
            raise AssertionError("axis-linear dispatch must not call health")

    adapter = SimpleNamespace(plan_request_from_xyzabc=lambda **kwargs: None)
    tool_api = FakeToolApi()
    registry = simulation_service.PlannerRegistry(
        tool_api=tool_api,
        adapters={"A": adapter, "B": adapter},
        warmup=False,
    )
    response = registry.plan_axis_linear({
        "arm": "a",
        "start_joints_deg": [0.0] * 7,
        "other_joints_deg": [0.0] * 7,
        "reference_frame": "TOOL",
        "axis": "Z",
        "distance_m": -0.125,
        "vel_mm_s": 300,
        "acc_mm_s2": 200,
        "freq_hz": 50,
        "max_attempts": 8,
    })

    assert isinstance(tool_api.request, PlanAxisLinearRequest)
    assert tool_api.request.arm == "A"
    assert tool_api.request.reference_frame == "tool"
    assert tool_api.request.axis == "z"
    assert tool_api.request.distance_m == -0.125
    assert response["planner"] == "curobo"
    assert response["point_count"] == 6


def test_mujoco_and_curobo_use_the_same_shared_table_definition():
    from marvin import scenes
    from SDK_curobo import scene_config

    assert scenes.TABLE_TOP_Z == scene_config.TABLE_TOP_Z
    assert scenes.TABLE_CENTER == scene_config.TABLE_CENTER
    assert scenes.TABLE_HALF == scene_config.TABLE_HALF
    assert scenes._table_boxes() == scene_config.table_boxes()


def _runner_tree():
    return ast.parse(RUNNER_PATH.read_text(encoding="utf-8"))


def _runner_function_source(name):
    source = RUNNER_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    function = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    return ast.get_source_segment(source, function)


def _load_lifecycle_helpers(*, popen, no_service=False):
    tree = _runner_tree()
    functions = [
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name in {"start_curobo_service", "stop_curobo_service"}
    ]
    namespace = {
        "os": os,
        "sys": SimpleNamespace(executable="/env/bin/python"),
        "subprocess": SimpleNamespace(
            Popen=popen,
            TimeoutExpired=subprocess.TimeoutExpired,
        ),
        "REPO_ROOT": "/srv/tianji-simulation",
        "_planner_service_health": lambda url: False,
        "args": SimpleNamespace(
            no_curobo_service=no_service,
            curobo_host="127.0.0.1",
            curobo_port=18110,
            scene="pickplace",
            tianji_base="/srv/tianji_base",
        ),
        "log": SimpleNamespace(
            info=lambda *args, **kwargs: None,
            exception=lambda *args, **kwargs: None,
        ),
    }
    module = ast.fix_missing_locations(
        ast.Module(body=functions, type_ignores=[])
    )
    exec(compile(module, str(RUNNER_PATH), "exec"), namespace)
    return namespace


def test_digital_twin_curobo_lifecycle_wiring_stays_owned_and_non_fatal():
    source = RUNNER_PATH.read_text(encoding="utf-8")
    start_source = _runner_function_source("start_curobo_service")
    mujoco_source = _runner_function_source("main_mujoco")

    assert '"--no-curobo-service"' in source
    assert "if args.no_curobo_service" in start_source
    assert "sys.executable" in start_source
    assert "except OSError" in start_source
    assert "return None" in start_source
    assert mujoco_source.index(
        "curobo_process = start_curobo_service()"
    ) < mujoco_source.index("VirtualMarvinController(")
    finally_source = mujoco_source.split("finally:", maxsplit=1)[1]
    assert "stop_curobo_service(curobo_process)" in finally_source


class FakeProcess:
    def __init__(self):
        self.pid = 4321
        self.terminate_calls = 0
        self.kill_calls = 0
        self.wait_calls = []

    def poll(self):
        return None

    def terminate(self):
        self.terminate_calls += 1

    def wait(self, *, timeout):
        self.wait_calls.append(timeout)

    def kill(self):
        self.kill_calls += 1


def test_lifecycle_helpers_only_stop_the_child_the_launcher_returned():
    owned = FakeProcess()
    unrelated = FakeProcess()
    popen_calls = []

    def fake_popen(command, *, cwd):
        popen_calls.append((command, cwd))
        return owned

    lifecycle = _load_lifecycle_helpers(popen=fake_popen)
    started = lifecycle["start_curobo_service"]()
    lifecycle["stop_curobo_service"](started)

    assert started is owned
    assert popen_calls == [
        (
            [
                "/env/bin/python",
                "/srv/tianji-simulation/scripts/run_curobo_planner_service.py",
                "--host",
                "127.0.0.1",
                "--port",
                "18110",
                "--scene",
                "pickplace",
                "--tianji-base",
                "/srv/tianji_base",
            ],
            "/srv/tianji-simulation",
        )
    ]
    assert owned.terminate_calls == 1
    assert owned.wait_calls == [5.0]
    assert owned.kill_calls == 0
    assert unrelated.terminate_calls == 0
    assert unrelated.wait_calls == []
    assert unrelated.kill_calls == 0


def test_lifecycle_reuses_healthy_planner_without_creating_or_stopping_it():
    popen_calls = []
    health_urls = []

    def forbidden_popen(*args, **kwargs):
        popen_calls.append((args, kwargs))
        raise AssertionError("healthy planner must be reused")

    lifecycle = _load_lifecycle_helpers(popen=forbidden_popen)
    started = lifecycle["start_curobo_service"](
        health_probe=lambda url: health_urls.append(url) or True,
        process_factory=forbidden_popen,
    )
    lifecycle["stop_curobo_service"](started)

    assert started is None
    assert health_urls == ["http://127.0.0.1:18110"]
    assert popen_calls == []


def test_lifecycle_helpers_honor_disable_and_tolerate_start_failure():
    popen_calls = []

    def recording_popen(*args, **kwargs):
        popen_calls.append((args, kwargs))
        raise AssertionError("disabled launcher must not create a child")

    disabled = _load_lifecycle_helpers(
        popen=recording_popen,
        no_service=True,
    )
    assert disabled["start_curobo_service"]() is None
    assert popen_calls == []

    def failing_popen(*args, **kwargs):
        raise OSError("planner executable unavailable")

    failing = _load_lifecycle_helpers(popen=failing_popen)
    assert failing["start_curobo_service"]() is None
# ========================================
# MODIFICATION END: SDK_CUROBO canonical simulation delegation
# ========================================
