"""自动操作者的动作逻辑：代替人手移动、下压和抬起。加力由从端完成。不依赖 ROS，只用于模拟从端。"""
import math

from .press import AssistState


class Autopilot:
    def __init__(self, speed=0.08, press_speed=0.05, lift_speed=0.1, hover=0.02, push=0.03):
        self.speed, self.press_speed, self.lift_speed = speed, press_speed, lift_speed  # m/s
        self.hover, self.push = hover, push   # 移动高度；手最多推到板面以下多少 (m)
        self.target = None
        self._lifting = False

    def step(self, dt, position, goal, state):
        """goal：要按的格心（基座系，z 为板面），None = 没有要按的格。返回末端目标 (x, y, z)。"""
        if self.target is None:
            self.target = list(position)
        x, y, z = self.target
        if goal is None:
            return tuple(self.target)
        up = goal[2] + self.hover
        if state in (AssistState.UNLOAD, AssistState.WAIT_HAND, AssistState.HOLD_COMM, AssistState.HOLD_SENSOR):
            self._lifting = True
        dx, dy = goal[0] - x, goal[1] - y
        far = math.hypot(dx, dy)
        if self._lifting or far > 5e-4:
            if z < up - 1e-6:
                z = min(up, z + self.lift_speed * dt)
            elif z > up + 1e-3:
                z = max(up, z - self.lift_speed * dt)
            else:
                self._lifting = False
                s = min(1.0, self.speed * dt / far) if far > 0 else 0.0
                x, y = x + dx * s, y + dy * s
        elif state not in (AssistState.SETTLE, AssistState.LOAD):
            z = max(goal[2] - self.push, z - self.press_speed * dt)
        self.target = [x, y, z]
        return x, y, z
