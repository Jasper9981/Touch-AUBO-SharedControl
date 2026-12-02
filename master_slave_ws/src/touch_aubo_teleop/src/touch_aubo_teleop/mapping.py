"""供旧分段/mock 模式使用的纯位置映射；不依赖 ROS，位置及距离限制均以米计。"""
import math


def vector(value):
    """验证三维输入并转换为浮点元组，避免无效数值进入运动计算。"""
    if len(value) != 3 or not all(math.isfinite(x) for x in value):
        raise ValueError('Expected three finite coordinates')
    return tuple(float(x) for x in value)


class PositionMapper:
    """按键控制的相对位置映射，包含轴变换、偏移半径和分段步长限制。"""
    def __init__(self, scale=0.5, axes=(2, 0, 1), signs=(-1, -1, 1),
                 radius=0.08, step=0.005, master_jump=0.03):
        if sorted(axes) != [0, 1, 2] or any(s not in (-1, 1) for s in signs):
            raise ValueError('axes must be a permutation; signs must be +/-1')
        if not all(math.isfinite(x) and x > 0 for x in (scale, radius, step, master_jump)):
            raise ValueError('Limits and scale must be positive and finite')
        self.scale, self.axes, self.signs = scale, axes, signs
        self.radius, self.step, self.master_jump = radius, step, master_jump
        # 启动时要求先松键，防止程序启动后因按键已按住而意外使能。
        self.release_required = True
        self.active = False

    def stop(self):
        """故障锁定：清除跟随状态，并要求重新松键。"""
        self.active = False
        self.release_required = True

    def update(self, master, slave, pressed):
        """返回本段目标位置；未使能、松键或检测到突跳时返回 None。"""
        master, slave = vector(master), vector(slave)
        if not pressed:
            self.active = False
            self.release_required = False
            return None
        if self.release_required:
            return None
        if not self.active:
            # 每次重新按下时同时记录两端锚点，主手可在松键期间重新摆放。
            self.master_anchor, self.slave_anchor = master, slave
            self.previous = master
            self.active = True
        if math.dist(master, self.previous) > self.master_jump:
            self.stop()
            return None
        self.previous = master
        # axes 决定轴对应关系，signs 决定方向，scale 决定主从位移比例。
        delta = [self.scale * self.signs[i] * (master[self.axes[i]] - self.master_anchor[self.axes[i]])
                 for i in range(3)]
        length = math.sqrt(sum(d*d for d in delta))
        if length > self.radius:
            # 沿原方向将目标压回本次按键会话的球形偏移范围。
            delta = [d*self.radius/length for d in delta]
        target = [self.slave_anchor[i] + delta[i] for i in range(3)]
        offset = [target[i] - slave[i] for i in range(3)]
        distance = math.sqrt(sum(d*d for d in offset))
        if distance > self.step:
            # 只限制当前运动段长度，并非末端速度限制；连续伺服模式不使用此类。
            target = [slave[i] + offset[i]*self.step/distance for i in range(3)]
        return tuple(target)
