#!/usr/bin/env python3
"""Offline protocol validation: virtual controller + fake physics, REAL SDK client.

No Isaac Sim needed — the fake physics is a first-order lag toward commanded
targets. Runs test_twin_with_sdk.py as a subprocess against this host's IP.

    python3 test/test_twin_offline.py
"""

import logging
import os
import socket
import subprocess
import sys
import threading
import time

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.controller import VirtualMarvinController  # noqa: E402

logging.basicConfig(level=logging.INFO, format="[twin] %(message)s")


class FakePhysics:
    """First-order joint dynamics: pos -> target with time constant tau."""

    def __init__(self, tau=0.15, rate_hz=1000.0):
        self.lock = threading.Lock()
        self.pos = np.zeros((2, 7))
        self.vel = np.zeros((2, 7))
        self.target = self.pos.copy()
        self.grip = [1.0, 1.0]
        self.tau = tau
        self._dt = 1.0 / rate_hz
        self._last = time.monotonic()

    def get_joint_state(self):
        with self.lock:
            now = time.monotonic()
            dt = min(now - self._last, 0.05)
            self._last = now
            alpha = min(1.0, dt / self.tau)
            new_pos = self.pos + alpha * (self.target - self.pos)
            self.vel = (new_pos - self.pos) / max(dt, 1e-6)
            self.pos = new_pos
            return self.pos.copy(), self.vel.copy()

    # ========================================
    # MODIFICATION START: accept desired velocity from the virtual controller
    # ========================================
    def set_joint_target(self, arm_idx, pos_deg7, vel_deg_s7=None):
        with self.lock:
            self.target[arm_idx] = np.asarray(pos_deg7, dtype=float)
    # ========================================
    # MODIFICATION END: accept desired velocity from the virtual controller
    # ========================================

    def set_gripper_fraction(self, arm_idx, fraction):
        self.grip[arm_idx] = fraction


def host_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.connect(("8.8.8.8", 80))
    ip = s.getsockname()[0]
    s.close()
    return ip


# ========================================
# MODIFICATION START: isolate the offline controller from Docker-only interfaces
# ========================================
ip = host_ip()
physics = FakePhysics()
ctrl = VirtualMarvinController(
    physics,
    bind_ip=ip,
    log_commands=True,
).start()
# ========================================
# MODIFICATION END: isolate the offline controller from Docker-only interfaces
# ========================================
print(f"[twin] offline twin up — running SDK client against {ip}", flush=True)

proc = subprocess.run(
    [sys.executable, os.path.join(REPO_ROOT, "test", "test_twin_with_sdk.py"), "--ip", ip],
    timeout=180)
ctrl.stop()
sys.exit(proc.returncode)
