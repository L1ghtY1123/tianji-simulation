"""Latest-only background synchronization for the editable MuJoCo scene."""

# ========================================
# MODIFICATION START: add non-blocking scene synchronization
# ========================================
from __future__ import annotations

from collections.abc import Mapping
from copy import deepcopy
from pathlib import Path
import sys
import threading

from ..project_paths import resolve_tianji_base_root


TIANJI_BASE_ROOT = Path(resolve_tianji_base_root()).resolve()
if str(TIANJI_BASE_ROOT) not in sys.path:
    sys.path.insert(0, str(TIANJI_BASE_ROOT))

from SDK_curobo.scene_service_client import (  # noqa: E402
    CuroboSceneClient,
)


class SceneMailbox:
    """Thread-safe latest-only exchange between HTTP and physics threads."""

    def __init__(self):
        self._lock = threading.Lock()
        self._pending_configuration = None
        self._latest_configuration_revision = 0
        self._pending_physics = None
        self._apply_error = None

    def submit_configuration(self, snapshot):
        if not isinstance(snapshot, Mapping):
            raise ValueError("scene snapshot must be a mapping")
        revision = snapshot.get("config_revision")
        if (
            isinstance(revision, bool)
            or not isinstance(revision, int)
            or revision < 1
        ):
            raise ValueError("scene revision must be a positive integer")
        with self._lock:
            if revision < self._latest_configuration_revision:
                return False
            self._latest_configuration_revision = revision
            self._pending_configuration = deepcopy(snapshot)
            return True

    def consume_configuration(self):
        with self._lock:
            snapshot = self._pending_configuration
            self._pending_configuration = None
            return deepcopy(snapshot)

    # ========================================
    # MODIFICATION START: reset revision tracking after scene service restart
    # ========================================
    def reset_configuration_epoch(self):
        """Discard the old service epoch before accepting lower revisions."""

        with self._lock:
            self._pending_configuration = None
            self._latest_configuration_revision = 0
    # ========================================
    # MODIFICATION END: reset revision tracking after scene service restart
    # ========================================

    def publish_physics(self, payload):
        if not isinstance(payload, Mapping):
            raise ValueError("scene physics payload must be a mapping")
        with self._lock:
            self._pending_physics = deepcopy(payload)

    def consume_physics(self):
        with self._lock:
            payload = self._pending_physics
            self._pending_physics = None
            return deepcopy(payload)

    def report_apply_error(self, error):
        with self._lock:
            self._apply_error = None if error is None else str(error)

    def apply_error(self):
        with self._lock:
            return self._apply_error


class SceneSynchronizer:
    """Perform bounded HTTP scene work outside the MuJoCo control loop."""

    def __init__(
        self,
        *,
        mailbox=None,
        client=None,
        base_url=None,
        poll_interval_s=0.05,
    ):
        interval = float(poll_interval_s)
        if interval <= 0.0:
            raise ValueError("poll_interval_s must be positive")
        self.mailbox = SceneMailbox() if mailbox is None else mailbox
        self.client = (
            CuroboSceneClient(
                base_url=base_url,
                timeout_s=0.2,
            )
            if client is None
            else client
        )
        self.poll_interval_s = interval
        self._stop_event = threading.Event()
        self._thread = None
        self._status_lock = threading.Lock()
        self._status = {
            "running": False,
            "connected": False,
            "last_error": None,
            "config_revision": None,
            "applied_revision": None,
        }
        self._last_submitted_revision = 0

    def _update_status(self, **values):
        with self._status_lock:
            self._status.update(values)

    def status(self):
        with self._status_lock:
            return dict(self._status)

    def _sync_once(self):
        snapshot = self.client.snapshot()
        revision = snapshot.get("config_revision")
        # ========================================
        # MODIFICATION START: recover when a restarted service resets revisions
        # ========================================
        valid_revision = (
            isinstance(revision, int)
            and not isinstance(revision, bool)
        )
        scene_service_epoch_reset = (
            valid_revision
            and revision < self._last_submitted_revision
        )
        if scene_service_epoch_reset:
            self.mailbox.reset_configuration_epoch()
            self._last_submitted_revision = 0
            snapshot = deepcopy(snapshot)
            snapshot["scene_service_epoch_reset"] = True
        # ========================================
        # MODIFICATION END: recover when a restarted service resets revisions
        # ========================================
        if snapshot.get("enabled") is True and (
            isinstance(revision, int)
            and not isinstance(revision, bool)
            and revision > self._last_submitted_revision
        ):
            self.mailbox.submit_configuration(snapshot)
            self._last_submitted_revision = revision

        physics = self.mailbox.consume_physics()
        if physics is not None:
            if physics.get("applied_revision") == revision:
                self.client.publish_physics(
                    applied_revision=physics["applied_revision"],
                    object_pose_wxyz=physics["object_pose_wxyz"],
                )

        self._update_status(
            connected=True,
            last_error=self.mailbox.apply_error(),
            config_revision=revision,
            applied_revision=snapshot.get("applied_revision"),
        )

    def _run(self):
        self._update_status(running=True)
        try:
            while not self._stop_event.is_set():
                try:
                    self._sync_once()
                except Exception as error:
                    self._update_status(
                        connected=False,
                        last_error=str(error),
                    )
                self._stop_event.wait(self.poll_interval_s)
        finally:
            self._update_status(running=False)

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return self
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="mujoco-scene-sync",
            daemon=True,
        )
        self._thread.start()
        return self

    def stop(self, timeout_s=2.0):
        self._stop_event.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=float(timeout_s))
        self._thread = None
# ========================================
# MODIFICATION END: add non-blocking scene synchronization
# ========================================
