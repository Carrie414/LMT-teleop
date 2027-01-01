"""测试用：按给定刚度合成从端逐级加力的状态帧。"""
from tactile_explorer.press import AssistState, Stop
from tactile_explorer.protocol import PressTelemetry


TRUE_K = {'H': 8.0, 'M': 1.8, 'S': 0.4}    # 合成数据用的刚度 (N/mm)，不代表实物
UNSURE_K = 2.75      # 落在中、硬之间的复测区


def true_k(board, cell):
    return TRUE_K[board.material(cell)]


def levels_for(k, c0=0.0):
    """线性格子的 (各级数据, 停止原因, 停止点)，规则与 press_assist.hpp 相同。"""
    c, out = 1 / k + c0, [(1.0, 0.0)]
    for f in (2.0, 3.0, 4.0, 5.0):
        if (f - 1) * c >= 8.0:
            return out, Stop.DEPTH, (1 + 8 / c, 8.0)
        out.append((f, (f - 1) * c))
        if len(out) >= 3 and k >= 3.0:
            return out, Stop.HARD, out[-1]
    return out, Stop.MAX_FORCE, out[-1]


class FakePress:
    """press() 逐帧产出 (t, x, y, 高度, 力, PressTelemetry)。"""

    def __init__(self, t=0.0):
        self.t, self.id = t, 0

    def frame(self, x, y, h, f, state, done, stop=Stop.NONE, end=(0.0, 0.0), levels=(), bounces=0):
        self.t += 0.005
        n = list(levels) + [(0.0, 0.0)] * (5 - len(levels))
        return (self.t, x, y, h, f, PressTelemetry.from_values(
            [self.id, done, state, stop, len(levels), bounces, 0, f, 0, f, *end, *(a for a, _ in n), *(b for _, b in n)]))

    def idle(self, seconds, x=0.0, y=0.0):
        for _ in range(int(seconds / 0.005)):
            yield self.frame(x, y, 20.0, 0.0, AssistState.FREE, self.id)

    def press(self, x, y, k=None, stop=None, slip=0.0, bounces=0, c0=0.0):
        yield from self.idle(0.02, x, y)
        done, self.id = self.id, self.id + 1
        levels, why, end = levels_for(k, c0) if k else ([(1.0, 0.0)], Stop.NONE, (1.0, 0.0))
        why = stop or why
        yield self.frame(x, y, 0.0, 1.0, AssistState.SETTLE, done)
        yield self.frame(x + slip, y, -1.0, 3.0, AssistState.LOAD, done, levels=levels)
        yield self.frame(x, y, 0.0, 0.0, AssistState.UNLOAD, done, why, end, levels, bounces)
        for _ in range(3):
            yield self.frame(x, y, 10.0, 0.0, AssistState.WAIT_HAND, self.id, why, end, levels, bounces)
