"""Virtual JODELL RAG parallel gripper on the controller's CAN-FD passthrough.

Emulates the register protocol that gripper/rag_gripper_api.py speaks
(16-byte CAN-FD frames: LE4 extended CAN id + data). The real gripper is a
JODELL RAG 100-050 (0..10050 counts of 0.01 mm; bigger = more open). The twin
maps its stroke to the sim gripper via `open_fraction` (0 closed .. 1 open).
"""

import struct

PRODUCT_ID = 0x01
LEGACY_PRODUCT_ID = 0x7A
EXT_FLAG = 0x80000000
FRAME_LEN = 16

REG_INFO = 0x01
REG_STATE = 0x05
REG_MODE = 0x10
REG_TORQUE = 0x11
REG_SPEED = 0x12
REG_POSITION = 0x13
REG_ERROR = 0x20

POS_MAX = 10050
# A settled physics servo can retain a few encoder counts of position error.
# This 0.05 mm state tolerance never replaces the measured position register.
POSITION_TOLERANCE_COUNTS = 5.0
MODEL_NAME = b"JODELL-RAG-SIN"

STATE_WAIT = 0
STATE_OPENING = 2
STATE_OPENING_BLOCKED = 3
STATE_CLOSING = 4
STATE_CLOSING_BLOCKED = 5

FULL_SPEED_COUNTS_S = 10050.0   # full stroke per second at speed=100%


class VirtualRAGGripper:
    def __init__(self, dev_id=1):
        self.dev_id = dev_id
        self.mode = 0
        self.torque_pct = 40
        self.speed_pct = 60
        self.position = float(POS_MAX)   # start open
        self.command_position = float(POS_MAX)
        self.target = float(POS_MAX)
        self.error = 0
        self._stationary_s = 0.
        self._has_feedback = False
        self._remaining_at_progress = None

    @property
    def open_fraction(self):
        """Rate-limited motor reference, independent of contact-limited feedback."""
        return max(0.0, min(1.0, self.command_position / POS_MAX))

    @property
    def action_state(self):
        if abs(self.target - self.position) <= POSITION_TOLERANCE_COUNTS:
            return STATE_WAIT
        if (self._has_feedback and self._stationary_s >= .15
                and abs(self.target - self.command_position) < 1.0):
            return STATE_OPENING_BLOCKED if self.target > self.position else STATE_CLOSING_BLOCKED
        return STATE_OPENING if self.target > self.position else STATE_CLOSING

    def tick(self, dt, measured_open_fraction=None):
        step = FULL_SPEED_COUNTS_S * max(self.speed_pct, 1) / 100.0 * dt
        delta = self.target - self.command_position
        if abs(delta) <= step:
            self.command_position = self.target
        else:
            self.command_position += step if delta > 0 else -step
        self._has_feedback = measured_open_fraction is not None
        measured = (max(0., min(1., measured_open_fraction)) * POS_MAX
                    if self._has_feedback else self.command_position)
        remaining = abs(self.target - measured)
        # Contact can jitter by a few encoder counts. A blocked drive has stopped making
        # measurable progress toward its target after the motor reference has arrived.
        if (not self._has_feedback or self.command_position != self.target or
                self._remaining_at_progress is None or
                self._remaining_at_progress - remaining >= POSITION_TOLERANCE_COUNTS):
            self._remaining_at_progress = remaining
            self._stationary_s = 0.
        else:
            self._stationary_s += dt
        self.position = measured

    # ------------------------------------------------------------------ protocol
    def handle_frame(self, data):
        """Handle one 16-byte CAN-FD frame; return a reply frame or None."""
        if len(data) < 4:
            return None
        can_id = struct.unpack_from("<I", data)[0] & ~EXT_FLAG
        dev = can_id & 0x7F
        write = bool(can_id & 0x80)
        product = (can_id >> 8) & 0xFF
        reg = (can_id >> 16) & 0xFF
        sub = (can_id >> 24) & 0x1F
        if dev != (self.dev_id & 0x7F) or product not in (PRODUCT_ID, LEGACY_PRODUCT_ID):
            return None
        payload = data[4:]

        if write:
            if reg == REG_MODE and len(payload) >= 1:
                self.mode = payload[0]
            elif reg == REG_TORQUE and len(payload) >= 2:
                self.torque_pct = min(100, struct.unpack_from("<H", payload)[0])
            elif reg == REG_SPEED and len(payload) >= 2:
                self.speed_pct = struct.unpack_from("<H", payload)[0]
            elif reg == REG_POSITION and len(payload) >= 2:
                self.target = float(min(POS_MAX, struct.unpack_from("<H", payload)[0]))
                self._stationary_s = 0.
                self._remaining_at_progress = None
            elif reg == REG_ERROR:
                self.error = 0
            return None                     # writes are not acknowledged

        # read request -> reply with same id minus the write bit
        if reg == REG_INFO:
            body = MODEL_NAME
        elif reg == REG_STATE:
            body = bytes([self.action_state])
        elif reg == REG_MODE:
            body = bytes([self.mode])
        elif reg == REG_TORQUE:
            body = struct.pack("<H", int(self.torque_pct))
        elif reg == REG_SPEED:
            body = struct.pack("<H", int(self.speed_pct))
        elif reg == REG_POSITION:
            body = struct.pack("<H", int(round(self.position)))
        elif reg == REG_ERROR:
            body = struct.pack("<H", self.error)
        else:
            return None
        rid = (sub << 24) | (reg << 16) | (product << 8) | (self.dev_id & 0x7F)
        frame = struct.pack("<I", rid | EXT_FLAG) + body
        return frame[:FRAME_LEN] + bytes(FRAME_LEN - min(len(frame), FRAME_LEN))
