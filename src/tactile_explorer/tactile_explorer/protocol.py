"""从端协议的 Python 读写，与 teleop_common/protocol.hpp、press_assist.hpp 对应。不依赖 ROS。"""
import struct
import time
from dataclasses import dataclass

from .press import AssistState, Stop

MAGIC, VERSION = 0x4C4D5431, 2
HEADER = '<IHBBIQIQI'                       # 36 字节，PacketHeader
COMMAND = HEADER + 'BBH10d'
STATE = HEADER + '13dI'
MONITOR = HEADER + '13d7dII' + 'IIBBBB6f10f'
TYPE_STATE, TYPE_MONITOR = 2, 3
STATUS_WATCHDOG, STATUS_SIMULATED, STATUS_FORCE_VALID = 1 << 1, 1 << 5, 1 << 6
assert (struct.calcsize(COMMAND), struct.calcsize(STATE), struct.calcsize(MONITOR)) == (120, 144, 280)


@dataclass(frozen=True)
class PressTelemetry:
    """从端逐级加力的实时状态和最近一次结果。"""
    press_id: int
    done_id: int
    state: AssistState
    stop: Stop
    bounces: int
    target: float       # 当前一级的目标力 (N)
    force: float        # 扣除零点后的法向力 (N)
    depth: float        # 从零点起的压入 (mm)
    peak: float
    end_force: float
    end_depth: float
    levels: tuple       # ((力 N, 深度 mm), ...)，第 0 级是零点

    @classmethod
    def from_values(cls, v):
        """v：/teleop/press 的 22 个数；监视包里的字段顺序相同。"""
        if len(v) != 22:
            raise ValueError(f'逐级加力数据应有 22 个数，收到 {len(v)} 个')
        n = int(v[4])
        return cls(int(v[0]), int(v[1]), AssistState(int(v[2])), Stop(int(v[3])), int(v[5]),
                   *(float(x) for x in v[6:12]), tuple(zip(map(float, v[12:12 + n]), map(float, v[17:17 + n]))))


@dataclass(frozen=True)
class Monitor:
    seq: int
    position: tuple
    force: tuple
    force_valid: bool
    simulated: bool
    press: PressTelemetry


def _unpack(fmt, kind, data):
    if len(data) != struct.calcsize(fmt):
        return None
    f = struct.unpack(fmt, data)
    return f if f[0] == MAGIC and f[1] == VERSION and f[2] == kind else None


def parse_monitor(data):
    f = _unpack(MONITOR, TYPE_MONITOR, data)
    if f is None:
        return None
    status = f[30]
    return Monitor(f[4], f[9:12], f[19:22], bool(status & STATUS_FORCE_VALID), bool(status & STATUS_SIMULATED),
                   PressTelemetry.from_values(f[31:]))


def parse_state(data):
    """返回 (位置, 是否模拟从端)；不是状态包时返回 None。"""
    f = _unpack(STATE, TYPE_STATE, data)
    return None if f is None else (f[9:12], bool(f[-1] & STATUS_SIMULATED))


def pack_command(seq, target, clutch=True):
    """target = None 表示还没有目标，从端只回状态。"""
    x, y, z = target or (0.0, 0.0, 0.0)
    return struct.pack(COMMAND, MAGIC, VERSION, 1, 0, seq, time.time_ns(), 0, 0, 0, 1, int(clutch),
                       0 if target else 1, x, y, z, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
