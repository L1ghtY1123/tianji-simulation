"""Digital twin of the Tianji Marvin robot controller.

Emulates the real controller's UDP protocol (from TJ_FX_ROBOT_CONTRL_SDK
contrlSDK100343 sources) so the UNMODIFIED vendor stack — libMarvinSDK.so,
SDK_PYTHON/fx_robot.py, marvin_web/gui/teleop, gripper/rag_gripper_api.py —
controls the Isaac Sim Marvin instead of the real robot. Point the SDK at this
machine's IP instead of 192.168.1.190.

Wire protocol (reverse-engineered from open SDK sources, verified byte-exact):
- SDK -> controller: UDP to <robot_ip>:4729. Command frames: b'FY' header
  [magic2|cell_count|len_lo|len_hi|head_crc|data_crc] + cells
  [ins|sz_hi|sz_lo|hdr_crc|data_crc|payload]; bare 1-byte cells 115/215 (stop
  trajectory). Channel frames: b'CH' + DDSS (CAN/COM passthrough, grippers).
- controller -> SDK: UDP to <client_ip>:4730 at ~1 kHz. State frames:
  b'FX' + raw DCSS struct (1428 B). Channel replies: b'CH' + DDSS.
"""

from .controller import VirtualMarvinController  # noqa: F401
from .protocol import DCSS, DDSS, RT_IN, RT_OUT, StateCtr  # noqa: F401
from .rag_gripper import VirtualRAGGripper  # noqa: F401
