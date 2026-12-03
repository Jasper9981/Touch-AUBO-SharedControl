"""学习入口：训练超参数集中于此；运动学/安全参数仍以 C++ control.h 为准。"""
from dataclasses import dataclass, asdict


@dataclass(frozen=True)
class SACSettings:
    observation_size: int = 44
    hidden_size: int = 64  # C++ 部署器要求两层 64 节点，改变结构须同步部署格式。
    learning_rate: float = 3e-4
    discount: float = 0.99
    target_update: float = 0.005
    batch_size: int = 128
    replay_capacity: int = 100000
    warmup_steps: int = 1000
    initial_log_temperature: float = -2.0
    target_entropy: float = -1.0  # 一维归一化动作，不是自主权重本身的熵。

    def to_dict(self):
        return asdict(self)
