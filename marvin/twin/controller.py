"""Virtual Marvin controller: speaks the real controller's UDP protocol.

Runs a ~1 kHz loop in its own thread: receives command/channel frames from the
unmodified vendor SDK on :4729, applies them to a physics adapter (Isaac Sim),
and streams b'FX'+DCSS state frames back to the client's :4730.

The physics adapter must provide (thread-safe, non-blocking):
    get_joint_state() -> (pos_deg, vel_deg)   # numpy arrays shaped (2, 7), arms A,B
    # ========================================
    # MODIFICATION START: document standard PD trajectory reference transport
    # ========================================
    set_joint_target(arm_idx, pos_deg_7, vel_deg_s_7)
    # ========================================
    # MODIFICATION END: document standard PD trajectory reference transport
    # ========================================
    set_gripper_fraction(arm_idx, fraction)   # 0.0 closed .. 1.0 open (optional)
"""

import ctypes
from contextlib import contextmanager
import logging
import socket
import struct
import threading
import time

import numpy as np

from . import protocol as P
from .base_peer import base_ip
from .rag_gripper import STATE_CLOSING_BLOCKED, STATE_OPENING_BLOCKED, STATE_WAIT, VirtualRAGGripper

log = logging.getLogger("marvin.twin")

TRAJ_DT = 0.02          # PLN trajectory points are authored at 50 Hz (CAxisSpPln m_ts)
LOW_SPEED_DEG_S = 0.5   # all-joints threshold for m_LowSpdFlag
CONTROLLER_VERSION = 100343
FY_CONTROLLER_VERSION = 100343007


# ========================================
# MODIFICATION START: derive desired velocity from 50 Hz trajectory points
# ========================================
def trajectory_velocity_deg_s(points, index, sample_dt_s=TRAJ_DT):
    """Return the sampled trajectory derivative at one original point."""

    trajectory = np.asarray(points, dtype=np.float64)
    if (
        trajectory.ndim != 2
        or trajectory.shape[0] < 1
        or trajectory.shape[1:] != (7,)
        or not np.isfinite(trajectory).all()
    ):
        raise ValueError("trajectory points must have shape N x 7 and be finite")
    if (
        isinstance(index, bool)
        or not isinstance(index, (int, np.integer))
        or index < 0
        or index >= len(trajectory)
    ):
        raise ValueError("trajectory index is out of range")
    try:
        sample_dt = float(sample_dt_s)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("trajectory sample period must be positive and finite") from error
    if not np.isfinite(sample_dt) or sample_dt <= 0.0:
        raise ValueError("trajectory sample period must be positive and finite")
    if len(trajectory) == 1:
        return np.zeros(7, dtype=np.float64)
    if index == 0:
        return (trajectory[1] - trajectory[0]) / sample_dt
    if index == len(trajectory) - 1:
        return (trajectory[-1] - trajectory[-2]) / sample_dt
    return (trajectory[index + 1] - trajectory[index - 1]) / (2.0 * sample_dt)
# ========================================
# MODIFICATION END: derive desired velocity from 50 Hz trajectory points
# ========================================


def trajectory_reference_deg(points, play_index, sample_dt_s=TRAJ_DT):
    """Sample a C1 position/velocity reference through the uploaded wire points."""
    if len(points) == 0:
        raise ValueError("trajectory must contain at least one point")
    if not np.isfinite(play_index) or not np.isfinite(sample_dt_s) or sample_dt_s <= 0:
        raise ValueError("trajectory index and sample period must be finite")
    last = len(points) - 1
    if play_index <= 0 or last == 0:
        return np.asarray(points[0], dtype=float).copy(), np.zeros(7)
    if play_index >= last:
        return np.asarray(points[-1], dtype=float).copy(), np.zeros(7)
    index = int(play_index)
    u = play_index - index
    start = np.asarray(points[index], dtype=float)
    stop = np.asarray(points[index + 1], dtype=float)
    # Slopes are in degrees per wire interval. Zero endpoint slopes join the
    # stationary dwell; interior slopes are shared by both adjacent cubics.
    start_slope = (stop - np.asarray(points[index - 1])) * .5 if index > 0 else np.zeros(7)
    stop_slope = (np.asarray(points[index + 2]) - start) * .5 if index + 1 < last else np.zeros(7)
    position = ((2*u**3 - 3*u**2 + 1)*start + (u**3 - 2*u**2 + u)*start_slope
                + (-2*u**3 + 3*u**2)*stop + (u**3 - u**2)*stop_slope)
    velocity = ((6*u**2 - 6*u)*start + (3*u**2 - 4*u + 1)*start_slope
                + (-6*u**2 + 6*u)*stop + (3*u**2 - 2*u)*stop_slope) / sample_dt_s
    return position, velocity


class _ArmState:
    def __init__(self):
        self.cur_state = 0            # 0 idle, 1 position, 2 pvt, 3 torque, 4 release
        self.err_code = 0
        self.imp_type = 0
        self.vel_ratio = 10
        self.acc_ratio = 10
        self.joint_cmd = None         # last commanded target (deg, np.array(7))
        self.joint_k = np.zeros(7, np.float32)
        self.joint_d = np.zeros(7, np.float32)
        self.clear_trajectory()

    def clear_trajectory(self):
        self.traj_batches = []      # indexed by native SDK batch serial for retries
        self.traj_expected = 0
        self.traj_points = []         # list of np.array(7) deg
        self.traj_state = 0           # 0 none, 1 receiving, 2 received, >=3 running
        self.traj_play_idx = 0.0


class VirtualMarvinController:
    def __init__(self, physics, bind_ip="0.0.0.0", state_hz=1000.0,
                 gripper_dev_ids=(1, 2), log_commands=True, controller_version=None):
        self.physics = physics
        self.state_hz = float(state_hz)
        self.log_commands = log_commands
        if controller_version not in (None, CONTROLLER_VERSION, FY_CONTROLLER_VERSION):
            raise ValueError("Unsupported Marvin controller protocol version")
        self._versions = {b"FX": controller_version or CONTROLLER_VERSION,
                          b"FY": controller_version or FY_CONTROLLER_VERSION}
        self._state_lock = threading.RLock()
        self.arms = [_ArmState(), _ArmState()]
        self.pad_echo = 0
        self.serial = 0
        self.dcss = P.DCSS()
        self.params = {
            "VERSION": CONTROLLER_VERSION,
            "R.A0.BASIC.Dof": 7, "R.A1.BASIC.Dof": 7,
        }
        self.grippers = [VirtualRAGGripper(dev_id=gripper_dev_ids[0]),
                         VirtualRAGGripper(dev_id=gripper_dev_ids[1])]
        self._ch_out = []             # queued b'CH' reply frames
        self._base_ip = base_ip()
        self._client_addr = None      # learned from first received packet
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        try:
            self._sock.bind((bind_ip, P.UDP_CTRL_PORT))
        except OSError as e:
            raise SystemExit(
                f"cannot bind UDP :{P.UDP_CTRL_PORT} ({e}) — another twin is "
                "already running? Find it with: pgrep -af run_digital_twin") from e
        self._stop = threading.Event()
        self._thread = None

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._thread = threading.Thread(target=self._spin, name="marvin-twin-ctrl", daemon=True)
        self._thread.start()
        log.info("virtual controller listening on UDP :%d (state -> client:%d)",
                 P.UDP_CTRL_PORT, P.UDP_CLIENT_PORT)
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        self._sock.close()

    # ------------------------------------------------------------------ main loop
    @contextmanager
    def scene_edit(self, resetting=False):
        """Keep scene compilation and controller command admission mutually exclusive."""
        with self._state_lock:
            if any(arm.cur_state or arm.traj_state for arm in self.arms):
                raise ValueError('请先停止轨迹并禁用双臂，再修改仿真场景')
            permitted = {STATE_WAIT, STATE_CLOSING_BLOCKED, STATE_OPENING_BLOCKED} if resetting else {STATE_WAIT}
            if any(gripper.action_state not in permitted for gripper in self.grippers):
                raise ValueError('夹爪正在运动，不能修改仿真场景')
            yield

    def _send_gripper_target(self, index, gripper):
        if hasattr(self.physics, 'set_gripper_command'):
            self.physics.set_gripper_command(index, gripper.open_fraction, gripper.torque_pct)
        elif hasattr(self.physics, 'set_gripper_fraction'):
            self.physics.set_gripper_fraction(index, gripper.open_fraction)

    def reset_scene_commands(self, startup_positions_deg):
        """Called inside scene_edit on the physics thread while both arms are disabled."""
        self.arms = [_ArmState(), _ArmState()]
        for index, gripper in enumerate(self.grippers):
            fresh = VirtualRAGGripper(dev_id=gripper.dev_id)
            fresh.mode, fresh.speed_pct, fresh.torque_pct = gripper.mode, gripper.speed_pct, gripper.torque_pct
            self.grippers[index] = fresh
            self._send_gripper_target(index, fresh)
        for index, position in enumerate(startup_positions_deg):
            self.physics.set_drive_gains(index, None)
            self.physics.set_joint_target(index, position, np.zeros(7))

    def _spin(self):
        period = 1.0 / self.state_hz
        next_t = previous_tick = time.monotonic()
        while not self._stop.is_set():
            with self._state_lock:
                now = time.monotonic()
                # The SDK's 50 Hz trajectory clock advances during rendering and OS scheduling delays.
                # Advance active paths before accepting a new RUN so it starts at its first sample.
                elapsed = now - previous_tick
                self._tick_trajectories(elapsed)
                previous_tick = now
                measured_grips = (self.physics.get_gripper_state()
                                  if hasattr(self.physics, 'get_gripper_state') else None)
                for i, g in enumerate(self.grippers):
                    g.tick(elapsed, None if measured_grips is None else measured_grips[i])
                    self._send_gripper_target(i, g)
                self._drain_rx()
                if self._client_addr is not None:
                    self._send_state()
                    while self._ch_out:
                        self._sock.sendto(self._ch_out.pop(0), (self._client_addr[0], P.UDP_CLIENT_PORT))
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:                      # fell behind; don't try to catch up in a burst
                next_t = time.monotonic()

    # ------------------------------------------------------------------ RX
    def _drain_rx(self):
        while True:
            try:
                buf, addr = self._sock.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError:
                return
            if addr[0] != self._base_ip:
                continue
            if self._client_addr is None:
                log.info("SDK client connected from %s:%d", *addr)
            self._client_addr = addr
            if buf[:2] == b"CH" and len(buf) == P.CHANNEL_FRAME_LEN:
                self._handle_channel(buf)
                continue
            if buf[:2] == b"FY":                     # contrlSDK100343 framing
                cells = P.parse_command_frame(buf)
            elif buf[:2] == b"FX":                   # legacy contrlSDK framing
                cells = P.parse_command_frame_legacy(buf)
            else:
                continue
            if cells is None:
                log.warning("dropped malformed %s frame (%d bytes)", buf[:2], len(buf))
                continue
            # The SDK reads VERSION using its command framing before it sends any
            # arm mode commands. Older FX clients use the original register value.
            self.params["VERSION"] = self._versions[buf[:2]]
            try:
                for ins, payload in cells:
                    self._check_supported(ins, payload)
            except (ValueError, struct.error) as error:
                log.warning("controller request rejected: %s", error)
                continue
            tags = []
            uploads = []
            frame_ok = True
            for ins, payload in cells:
                try:
                    if ins == P.CMD_RET_REQUES:
                        if len(payload) != 1:
                            raise ValueError("confirmation tag must have one byte")
                        tags.append(payload[0])
                    else:
                        upload = self._apply_cell(ins, payload)
                        if upload is not None:
                            uploads.append(upload)
                except Exception:
                    frame_ok = False
                    log.exception("error applying cell ins=%d", ins)
                    break
            # The SDK waits for each datagram's tag. Publish it before reading the next datagram.
            if frame_ok:
                for tag in tags:
                    self.pad_echo = tag
                    sent = self._send_state()
                    if not sent:
                        log.warning("confirmation send failed ack=%d", tag)
                    sent_ns = time.monotonic_ns() if sent else None
                    for name, serial, count, received, expected in uploads:
                        log.info("trajectory upload arm=%s serial=%d count=%d received=%d/%d "
                                 "ack=%d sent_monotonic_ns=%s", name, serial, count, received,
                                 expected, tag, sent_ns)
            if uploads and (not tags or not frame_ok):
                log.warning("unconfirmed trajectory upload batches=%s", uploads)

    # ------------------------------------------------------------------ commands
    @staticmethod
    def _check_supported(ins, payload):
        if ins in (P.CMD_CFG_OPERATION, P.CMD_RET_REQUES):
            return
        base = ins - 100 if ins >= 200 else ins
        if base == P.CMD_TRANS_STATE and struct.unpack("<i", payload)[0] not in (0, 1, 3):
            raise ValueError("virtual controller supports idle, position and joint impedance modes")
        if base == P.CMD_SET_IMP_TYPE and struct.unpack("<i", payload)[0] not in (0, 1):
            raise ValueError("Cartesian impedance and force control require a calibrated controller model")
        if base == P.CMD_SET_ZERO_SP and struct.unpack("<i6f", payload)[0] != 0:
            raise ValueError("drag teaching is unavailable on the virtual controller")
        if base in (P.CMD_SET_FORCE_CMD, P.CMD_SET_PVT_CMD, P.CMD_SET_ESTVEL_STEPS):
            raise ValueError(f"virtual controller cannot execute cell {ins}")

    def _apply_cell(self, ins, payload):
        if ins == P.CMD_CFG_OPERATION:
            self._handle_cfg(payload)
            return
        arm_idx = 0 if ins < 200 else 1
        base = ins - 100 * arm_idx
        arm = self.arms[arm_idx]
        name = "AB"[arm_idx]

        if base == P.CMD_TRANS_STATE:
            state = struct.unpack_from("<i", payload)[0]
            self._trans_state(arm_idx, state)
        elif base == P.CMD_SET_JOINT_VA:
            arm.vel_ratio, arm.acc_ratio = struct.unpack_from("<hh", payload)
            if self.log_commands:
                log.info("arm %s vel/acc ratio = %d%%/%d%%", name, arm.vel_ratio, arm.acc_ratio)
        elif base == P.CMD_SET_JOINT_CMD:
            # legacy: 7 float32; 100343: int32 serial + 7 float32
            if len(payload) not in (28, 32):
                raise ValueError(f"arm {name} invalid joint command length")
            if arm.cur_state != 1 and not (arm.cur_state == 3 and arm.imp_type == 1):
                raise ValueError(f"arm {name} cannot follow joint command in mode {arm.cur_state}")
            joints = np.frombuffer(payload, dtype="<f4", count=7, offset=len(payload)-28)
            self.physics.set_joint_target(arm_idx, joints, np.zeros(7))
            arm.joint_cmd = joints.copy()
            if self.log_commands:
                log.info("arm %s joint cmd: %s", name, np.round(joints, 2))
        elif base == P.CMD_SET_JOINT_KD:
            vals = np.asarray(struct.unpack("<14f", payload), dtype=np.float32)
            if not np.isfinite(vals).all() or (vals < 0).any():
                raise ValueError(f"arm {name} received invalid joint gains")
            arm.joint_k, arm.joint_d = vals[:7].copy(), vals[7:].copy()
            self._update_drive_gains(arm_idx)
        elif base == P.CMD_SET_IMP_TYPE:
            arm.imp_type, = struct.unpack("<i", payload)
            self._update_drive_gains(arm_idx)
            if self.log_commands:
                log.info("arm %s impedance type = %d", name, arm.imp_type)
        elif base == P.CMD_INIT_TRAJ:
            expected, = struct.unpack("<i", payload)
            if expected <= 0 or arm.traj_state >= 3:
                raise ValueError(f"arm {name} cannot initialize {expected} points in trajectory state {arm.traj_state}")
            arm.clear_trajectory()
            arm.traj_expected = expected
            arm.traj_state = 1
        elif base == P.CMD_SET_TRAJ:
            serial, = struct.unpack_from("<i", payload)
            pts = np.frombuffer(payload, dtype="<f4", offset=4).reshape(-1, 7)
            if arm.traj_state not in (1, 2, 3) or not 1 <= len(pts) <= 50 or not np.isfinite(pts).all():
                raise ValueError(f"arm {name} invalid trajectory batch {serial} in state {arm.traj_state}")
            if 0 <= serial < len(arm.traj_batches):
                if payload != arm.traj_batches[serial]:
                    raise ValueError(f"arm {name} conflicting repeat of trajectory batch {serial}")
            else:
                if (arm.traj_state != 1 or serial != len(arm.traj_batches)
                        or len(arm.traj_points) + len(pts) > arm.traj_expected):
                    raise ValueError(f"arm {name} unexpected trajectory batch {serial}")
                arm.traj_points.extend(pts.astype(np.float64))
                arm.traj_batches.append(payload)
                if len(arm.traj_points) == arm.traj_expected:
                    arm.traj_state = 2
            return name, serial, len(pts), len(arm.traj_points), arm.traj_expected
        elif base == P.CMD_RUN_TRAJ:
            if arm.cur_state != 1 or arm.traj_state not in (2, 3) or not arm.traj_points:
                raise ValueError(f"arm {name} cannot run trajectory in mode {arm.cur_state}, trajectory state {arm.traj_state}")
            if arm.traj_state == 2:
                arm.traj_state = 3
                arm.traj_play_idx = 0.0
                arm.joint_cmd, velocity = trajectory_reference_deg(arm.traj_points, 0.)
                self.physics.set_joint_target(arm_idx, arm.joint_cmd, velocity)
                if self.log_commands:
                    log.info("arm %s trajectory playback started", name)
        elif base == P.CMD_STOP_TRAJ:
            if arm.traj_state >= 3:
                self._hold_measured(arm_idx)
            arm.clear_trajectory()
        elif base == P.CMD_SET_TOOL:
            values = struct.unpack("<16f", payload)
            inn = self.dcss.m_In[arm_idx]
            inn.m_ToolKine[:], inn.m_ToolDyn[:] = values[:6], values[6:]
        elif base == P.CMD_SET_ZERO_SP:
            drag, *parameters = struct.unpack("<i6f", payload)
            self.dcss.m_In[arm_idx].m_DragSpType = drag
            self.dcss.m_In[arm_idx].m_DragSpPara[:] = parameters
        elif base == P.CMD_SET_CART_KD:
            *gains, frame = struct.unpack("<14fi", payload)
            inn = self.dcss.m_In[arm_idx]
            inn.m_Cart_KD_Type = frame
            inn.m_Cart_K[:], inn.m_Cart_KN = gains[:6], gains[6]
            inn.m_Cart_D[:], inn.m_Cart_DN = gains[7:13], gains[13]
        elif base == P.CMD_SET_FORCE_PIDUL:
            frame, *values = struct.unpack("<i14f", payload)
            inn = self.dcss.m_In[arm_idx]
            inn.m_Force_Type = frame
            inn.m_Force_Dir[:], inn.m_Force_PIDUL[:], inn.m_Force_AdjLmt = values[:6], values[6:13], values[13]
        else:
            raise ValueError(f"unsupported controller cell {ins}")

    def _hold_measured(self, arm_idx):
        pos, _ = self.physics.get_joint_state()
        arm = self.arms[arm_idx]
        arm.joint_cmd = pos[arm_idx].copy()
        self.physics.set_joint_target(arm_idx, arm.joint_cmd, np.zeros(7))

    def _update_drive_gains(self, arm_idx):
        arm = self.arms[arm_idx]
        if arm.cur_state == 3 and arm.imp_type == 1:
            # SDK joint gains are specified per degree. Both solvers use radians.
            gains = (tuple(np.rad2deg(arm.joint_k.astype(float))),
                     tuple(np.rad2deg(arm.joint_d.astype(float))))
        else:
            gains = None
        self.physics.set_drive_gains(arm_idx, gains)

    def _trans_state(self, arm_idx, state):
        arm = self.arms[arm_idx]
        if arm.cur_state == state:
            if state == 0:
                arm.clear_trajectory()
            return
        arm.clear_trajectory()
        self._hold_measured(arm_idx)
        arm.cur_state = state
        self._update_drive_gains(arm_idx)
        if self.log_commands:
            names = {0: "IDLE(servo off)", 1: "POSITION", 2: "PVT", 3: "TORQUE", 4: "RELEASE"}
            log.info("arm %s -> state %d %s", "AB"[arm_idx], state, names.get(state, "?"))

    def _handle_cfg(self, payload):
        parsed = P.parse_cfg_operation(payload)
        if parsed is None:
            return
        name, ptype, pins, value_i, value_f, serial = parsed
        d = self.dcss
        d.m_ParaName = name.encode("ascii", "ignore")[:29]
        d.m_ParaType = ptype
        d.m_ParaIns = pins
        d.m_ParaCmdSerial = serial
        if pins == P.CFG_OP_SET_INT32:
            self.params[name] = int(value_i)
            d.m_ParaValueI = int(value_i)
            if name in ("RESET0", "RESET1") and value_i == 0:
                arm_idx = int(name[-1])
                arm = self.arms[arm_idx]
                arm.err_code = 0
                if arm.cur_state == 100:
                    arm.cur_state = 0
                    self._hold_measured(arm_idx)
                    self._update_drive_gains(arm_idx)
                for axis in range(7):
                    self.params[f"SERVO{arm_idx}ERR{axis}"] = 0
            elif name in ("RESETS0", "RESETS1") and 0 <= value_i < 7:
                self.params[f"SERVO{name[-1]}ERR{value_i}"] = 0
            elif name in ("EMCY0", "EMCY1"):
                self._trans_state(int(name[-1]), 0)   # soft stop -> idle
        elif pins == P.CFG_OP_SET_DOUBLE:
            self.params[name] = float(value_f)
            d.m_ParaValueF = float(value_f)
        elif pins == P.CFG_OP_GET_INT32:
            d.m_ParaValueI = int(self.params.get(name, 0))
        elif pins == P.CFG_OP_GET_DOUBLE:
            d.m_ParaValueF = float(self.params.get(name, 0.0))
        d.m_ParaRetSerial = serial     # finished OK
        if self.log_commands:
            log.info("param %s op=%d serial=%d -> i=%d f=%.3f", name, pins, serial,
                     d.m_ParaValueI, d.m_ParaValueF)

    def _handle_channel(self, buf):
        req = P.DDSS.from_buffer_copy(buf, 2)
        arm_idx = 0 if req.m_CH == 1 else 1
        if req.m_SUB_CH != 1:          # only the CAN/CANFD channel is emulated
            return
        reply = self.grippers[arm_idx].handle_frame(bytes(req.m_Data[:req.m_Size]))
        if reply is None:
            return
        out = P.DDSS()
        out.m_CH = req.m_CH
        out.m_SUB_CH = req.m_SUB_CH
        out.m_Serial = req.m_Serial
        out.m_Size = len(reply)
        ctypes.memmove(out.m_Data, reply, len(reply))
        self._ch_out.append(P.build_channel_frame(out))

    # ------------------------------------------------------------------ trajectories
    def _tick_trajectories(self, dt):
        for arm_idx, arm in enumerate(self.arms):
            if arm.traj_state < 3 or not arm.traj_points:
                continue
            arm.traj_play_idx += dt / TRAJ_DT
            if arm.traj_play_idx >= len(arm.traj_points) - 1:
                target = arm.traj_points[-1]
                arm.clear_trajectory()
                # ========================================
                # MODIFICATION START: hold the final point with zero desired velocity
                # ========================================
                arm.joint_cmd = np.asarray(target, dtype=np.float64)
                self.physics.set_joint_target(
                    arm_idx,
                    arm.joint_cmd,
                    np.zeros(7, dtype=np.float64),
                )
                # ========================================
                # MODIFICATION END: hold the final point with zero desired velocity
                # ========================================
                if self.log_commands:
                    log.info("arm %s trajectory playback finished", "AB"[arm_idx])
                continue
            # Sample at the controller tick. Holding position for 20 ms while
            # requesting nonzero velocity creates a periodic PD torque pulse.
            target, velocity = trajectory_reference_deg(arm.traj_points, arm.traj_play_idx)
            arm.joint_cmd = np.asarray(target, dtype=np.float64)
            self.physics.set_joint_target(
                arm_idx,
                arm.joint_cmd,
                velocity,
            )

    # ------------------------------------------------------------------ TX
    def _send_state(self):
        pos_deg, vel_deg = self.physics.get_joint_state()
        d = self.dcss
        self.serial = (self.serial + 1) % 1000000
        for i, arm in enumerate(self.arms):
            st, out, inn = d.m_State[i], d.m_Out[i], d.m_In[i]
            st.m_CurState = arm.cur_state
            st.m_ERRCode = arm.err_code
            out.m_OutFrameSerial = self.serial
            out.m_FB_Joint_Pos[:] = pos_deg[i].astype(np.float32)
            out.m_FB_Joint_Vel[:] = vel_deg[i].astype(np.float32)
            out.m_FB_Joint_PosE[:] = pos_deg[i].astype(np.float32)
            if arm.joint_cmd is not None:
                cmd = np.asarray(arm.joint_cmd, dtype=np.float32)
                out.m_FB_Joint_Cmd[:] = cmd
                inn.m_Joint_CMD_Pos[:] = cmd
            out.m_LowSpdFlag = b"\x01" if np.all(np.abs(vel_deg[i]) < LOW_SPEED_DEG_S) else b"\x00"
            out.m_TrajState = bytes([min(arm.traj_state, 127)])
            inn.m_ImpType = arm.imp_type
            inn.m_Joint_Vel_Ratio = arm.vel_ratio
            inn.m_Joint_Acc_Ratio = arm.acc_ratio
            inn.m_Joint_K[:] = arm.joint_k
            inn.m_Joint_D[:] = arm.joint_d
            inn.m_InFrameSerial = self.serial
        d.m_Out[0].m_pad = bytes([self.pad_echo & 0xFF])
        d.m_Out[1].m_pad = bytes([self.pad_echo & 0xFF])
        try:
            self._sock.sendto(P.build_state_frame(d), (self._client_addr[0], P.UDP_CLIENT_PORT))
            return True
        except OSError:
            return False
