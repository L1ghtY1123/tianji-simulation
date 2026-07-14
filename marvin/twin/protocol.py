"""Wire structs and frame codecs for the Marvin controller UDP protocol.

Struct layouts mirror contrlSDK100343/FxRtCSDef.h exactly (verified:
sizeof(DCSS)=1428, sizeof(DDSS)=272, offsets identical to g++ on x86-64).
"""

import struct
from ctypes import (Structure, c_char, c_float, c_int, c_short, c_ubyte, sizeof)

UDP_CTRL_PORT = 4729   # controller listens here (SDK sends to <robot_ip>:4729)
UDP_CLIENT_PORT = 4730  # SDK listens here (controller streams to <client_ip>:4730)


class StateCtr(Structure):
    _fields_ = [("m_CurState", c_int), ("m_CmdState", c_int), ("m_ERRCode", c_int)]


class RT_IN(Structure):
    _fields_ = [
        ("m_RtInSwitch", c_int), ("m_ImpType", c_int), ("m_InFrameSerial", c_int),
        ("m_FrameMissCnt", c_short), ("m_MaxFrameMissCnt", c_short),
        ("m_SysCyc", c_int), ("m_SysCycMissCnt", c_short), ("m_MaxSysCycMissCnt", c_short),
        ("m_ToolKine", c_float * 6), ("m_ToolDyn", c_float * 10),
        ("m_Joint_CMD_Pos", c_float * 7),
        ("m_Joint_Vel_Ratio", c_short), ("m_Joint_Acc_Ratio", c_short),
        ("m_Joint_K", c_float * 7), ("m_Joint_D", c_float * 7),
        ("m_DragSpType", c_int), ("m_DragSpPara", c_float * 6),
        ("m_Cart_KD_Type", c_int), ("m_Cart_K", c_float * 6), ("m_Cart_D", c_float * 6),
        ("m_Cart_KN", c_float), ("m_Cart_DN", c_float),
        ("m_Force_FB_Type", c_int), ("m_Force_Type", c_int),
        ("m_Force_Dir", c_float * 6), ("m_Force_PIDUL", c_float * 7),
        ("m_Force_AdjLmt", c_float), ("m_Force_Cmd", c_float),
        ("m_SET_Tags", c_ubyte * 16), ("m_Update_Tags", c_ubyte * 16),
        ("m_PvtID", c_ubyte), ("m_PvtID_Update", c_ubyte),
        ("m_Pvt_RunID", c_ubyte), ("m_Pvt_RunState", c_ubyte),
    ]


class RT_OUT(Structure):
    _fields_ = [
        ("m_OutFrameSerial", c_int),
        ("m_FB_Joint_Pos", c_float * 7), ("m_FB_Joint_Vel", c_float * 7),
        ("m_FB_Joint_PosE", c_float * 7), ("m_FB_Joint_Cmd", c_float * 7),
        ("m_FB_Joint_CToq", c_float * 7), ("m_FB_Joint_SToq", c_float * 7),
        ("m_FB_Joint_Them", c_float * 7),
        ("m_EST_Joint_Firc", c_float * 7), ("m_EST_Joint_Firc_Dot", c_float * 7),
        ("m_EST_Joint_Force", c_float * 7), ("m_EST_Cart_FN", c_float * 6),
        ("m_TipDI", c_char), ("m_LowSpdFlag", c_char),
        ("m_pad", c_char),        # controller echoes the RET_REQUES tag here (arm A)
        ("m_TrajState", c_char),  # 0 none / 1 receiving / 2 received / >=3 running
    ]


class DCSS(Structure):
    _fields_ = [
        ("m_State", StateCtr * 2), ("m_In", RT_IN * 2), ("m_Out", RT_OUT * 2),
        ("m_ParaName", c_char * 30), ("m_ParaType", c_ubyte), ("m_ParaIns", c_ubyte),
        ("m_ParaValueI", c_int), ("m_ParaValueF", c_float),
        ("m_ParaCmdSerial", c_short), ("m_ParaRetSerial", c_short),
    ]


class DDSS(Structure):
    _fields_ = [
        ("m_CH", c_int),      # 1 = arm A channel buffer, 2 = arm B
        ("m_SUB_CH", c_int),  # 1 CAN/CANFD, 2 COM1, 3 COM2
        ("m_Serial", c_int), ("m_Size", c_int), ("m_Data", c_ubyte * 256),
    ]


assert sizeof(DCSS) == 1428, sizeof(DCSS)
assert sizeof(DDSS) == 272, sizeof(DDSS)

STATE_FRAME_LEN = sizeof(DCSS) + 2
CHANNEL_FRAME_LEN = sizeof(DDSS) + 2

# DCSSCmdType cells (arm B = +100)
CMD_TRANS_STATE = 101       # int32 state
CMD_SET_TOOL = 102          # 16 float32 (kine6 + dyn10)
CMD_SET_JOINT_VA = 103      # 2 int16 (vel%, acc%)
CMD_SET_JOINT_KD = 104      # 14 float32
CMD_SET_CART_KD = 105       # 14 float32 + 1 int32
CMD_SET_ZERO_SP = 106       # 1 int32 + 6 float32
CMD_SET_FORCE_PIDUL = 107   # 1 int32 + 14 float32
CMD_SET_JOINT_CMD = 108     # int32 serial + 7 float32 deg
CMD_SET_FORCE_CMD = 109     # 1 float32
CMD_SET_PVT_CMD = 110       # 1 raw byte (pvt id)
CMD_SET_IMP_TYPE = 111      # int32
CMD_INIT_TRAJ = 112         # int32 point count
CMD_SET_TRAJ = 113          # int32 serial + N*7 float32 (N<=50)
CMD_RUN_TRAJ = 114          # empty
CMD_STOP_TRAJ = 115         # BARE single byte, no cell header
CMD_SET_ESTVEL_STEPS = 121  # int32
CMD_CFG_OPERATION = 150     # 42-byte param block
CMD_RET_REQUES = 251        # 1 byte tag -> echo in m_Out[0].m_pad

CFG_OP_SET_INT32 = 101
CFG_OP_SET_DOUBLE = 102
CFG_OP_GET_INT32 = 103
CFG_OP_GET_DOUBLE = 104
CFG_OP_SAVE = 105


# Legacy (contrlSDK, the build shipped in SDK_PYTHON) cell payload sizes.
# Frame: b'FX' + count(1) + cells [ins(1)][payload]; no lengths, no checksums.
# Cell 113/213 (SET_TRAJ) is variable-length: int32 serial + N*7 float32 — the
# SDK always sends it as the only cell in its frame, so it consumes the rest.
LEGACY_CELL_SIZES = {
    CMD_TRANS_STATE: 4, CMD_SET_TOOL: 64, CMD_SET_JOINT_VA: 4,
    CMD_SET_JOINT_KD: 56, CMD_SET_CART_KD: 60, CMD_SET_ZERO_SP: 28,
    CMD_SET_FORCE_PIDUL: 60, CMD_SET_JOINT_CMD: 28, CMD_SET_FORCE_CMD: 4,
    CMD_SET_PVT_CMD: 1, CMD_SET_IMP_TYPE: 4, CMD_INIT_TRAJ: 4,
    CMD_SET_TRAJ: -1, CMD_RUN_TRAJ: 0, CMD_STOP_TRAJ: 0,
}


def parse_command_frame_legacy(buf):
    """Parse a legacy b'FX' command frame into [(ins, payload_bytes), ...]."""
    if len(buf) < 3 or buf[0:2] != b"FX":
        return None
    count = buf[2]
    cells = []
    pos = 3
    for _ in range(count):
        if pos >= len(buf):
            break
        ins = buf[pos]
        base = ins - 100 if ins >= 200 else ins
        if ins == CMD_CFG_OPERATION:
            size = 42
        elif ins == CMD_RET_REQUES:
            size = 1
        elif base in LEGACY_CELL_SIZES:
            size = LEGACY_CELL_SIZES[base]
            if size < 0:
                # variable (SET_TRAJ): int32 serial + N*28 bytes of points. It has
                # no length field — consume the rest of the frame, minus any
                # trailing bytes that are not a whole point (e.g. a RET_REQUES
                # tag cell appended by OnSetSendWaitResponse).
                rest = len(buf) - pos - 1
                size = 4 + ((rest - 4) // 28) * 28
        else:
            return cells                    # unknown ins: cannot resync without sizes
        payload = bytes(buf[pos + 1:pos + 1 + size])
        if len(payload) != size:
            break
        cells.append((ins, payload))
        pos += 1 + size
    return cells


def parse_command_frame(buf):
    """Parse a b'FY' command frame into [(ins, payload_bytes), ...].

    Mirrors the SDK's builder: header b'FY' + count + len_lo + len_hi +
    head_crc + data_crc, then cells [ins|sz_hi|sz_lo|hdr_crc|data_crc|data].
    Cells 115/215 are bare single bytes (SDK appends them without a header).
    Returns None if the frame is malformed.
    """
    if len(buf) < 7 or buf[0:2] != b"FY":
        return None
    if sum(buf[0:6]) % 256 != 0:          # head crc: bytes 0..4 + (256-sum)
        return None
    data_len = buf[3] + 256 * buf[4]
    if 7 + data_len > len(buf):
        return None
    if sum(buf[7:7 + data_len]) % 256 != buf[6]:   # frame data crc (plain sum)
        return None

    cells = []
    pos = 7
    end = 7 + data_len
    while pos < end:
        ins = buf[pos]
        if ins in (CMD_STOP_TRAJ, CMD_STOP_TRAJ + 100):   # bare byte cell
            cells.append((ins, b""))
            pos += 1
            continue
        if pos + 5 > end:
            break
        size = buf[pos + 1] * 256 + buf[pos + 2]
        if (buf[pos] + buf[pos + 1] + buf[pos + 2] + buf[pos + 3]) % 256 != 0:
            break                                          # cell header crc
        payload = bytes(buf[pos + 5:pos + 5 + size])
        if len(payload) != size or (sum(payload) + buf[pos + 4]) % 256 != 0:
            break                                          # cell data crc
        cells.append((ins, payload))
        pos += 5 + size
    return cells


def parse_cfg_operation(payload):
    """Cell 150 payload: name[30] + type(1) + ins(1) + int32 + float32 + int16."""
    if len(payload) < 42:
        return None
    name = payload[0:30].split(b"\x00")[0].decode("ascii", "ignore")
    ptype, pins = payload[30], payload[31]
    value_i, value_f, serial = struct.unpack_from("<if h", payload, 32)
    return name, ptype, pins, value_i, value_f, serial


def build_state_frame(dcss):
    return b"FX" + bytes(dcss)


def build_channel_frame(ddss):
    return b"CH" + bytes(ddss)
