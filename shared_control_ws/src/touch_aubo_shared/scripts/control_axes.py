#!/usr/bin/env python3
"""统一仿真任务坐标：+X右、+Y前、+Z上。原主端模型坐标保留在内部。"""
import numpy as np

# 与从臂控制器现有轴映射完全相同，是正交旋转，不含位移尺度。
MASTER_TO_TASK = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])


def master_to_task(position, scale=1.5):
    return float(scale) * MASTER_TO_TASK.dot(np.asarray(position, dtype=float))


def task_to_master(position, scale=1.5):
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('mapping scale must be positive and finite')
    return MASTER_TO_TASK.T.dot(np.asarray(position, dtype=float)) / float(scale)


# 交互控件的平移方向是其局部X轴；以下四元数使它经过主端安装旋转后
# 分别指向任务坐标+X/+Y/+Z。值顺序为 (x,y,z,w)。
TASK_AXIS_CONTROLS = [
    ('x', (0., -2**-.5, 0., 2**-.5)),
    ('y', (0., 0., 0., 1.)),
    ('z', (0., 0., 2**-.5, 2**-.5)),
]
