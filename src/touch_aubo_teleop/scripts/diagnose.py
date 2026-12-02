#!/usr/bin/env python3
"""只读诊断工具：显示主手、目标、从端位置和关节的变化范围，不发布运动指令。"""
import math
import threading
import time
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from touch_aubo_teleop.msg import MasterState

# 不同话题回调与打印循环并发运行，用锁保证统计数据一致。
lock = threading.Lock()
data, low, high = {}, {}, {}
status = '未收到状态'


def record(key, values, info=''):
    """累计每个坐标分量的最小/最大值，并记录最近接收时间。"""
    with lock:
        data[key] = (time.monotonic(), info)
        if key not in low:
            low[key], high[key] = list(values), list(values)
        low[key] = [min(a, b) for a, b in zip(low[key], values)]
        high[key] = [max(a, b) for a, b in zip(high[key], values)]


def pose(key, msg, info=''):
    p = msg.pose.position
    record(key, (p.x, p.y, p.z), info)


def joints(msg):
    # 按关节名称重新排序，避免不同发布者的关节顺序影响变化范围统计。
    values = dict(zip(msg.name, msg.position))
    names = ['shoulder_joint', 'upperArm_joint', 'foreArm_joint', 'wrist1_joint', 'wrist2_joint', 'wrist3_joint']
    if all(n in values for n in names):
        record('joints', [values[n] for n in names])


def state(msg):
    global status
    with lock:
        status = msg.data


if __name__ == '__main__':
    rospy.init_node('teleop_diagnose', anonymous=True)
    subs = [rospy.Subscriber('/teleop/master', MasterState,
                            lambda m: pose('master', m, '有效=%s 按键=%s' % (m.valid, m.clutch))),
            rospy.Subscriber('/teleop/target', PoseStamped, lambda m: pose('target', m)),
            rospy.Subscriber('/teleop/slave_pose', PoseStamped, lambda m: pose('slave', m)),
            rospy.Subscriber('/joint_states', JointState, joints),
            rospy.Subscriber('/teleop/status', String, state)]
    print('仅观察数据。先松键，再按住按键1移动几厘米；范围从本诊断启动时累计。', flush=True)
    while not rospy.is_shutdown():
        with lock:
            print('\n状态: ' + status, flush=True)
            for key in ('master', 'target', 'slave', 'joints'):
                if key not in data:
                    print('  %s: 未收到消息' % key, flush=True)
                    continue
                stamp, info = data[key]
                # 这里是诊断启动以来各分量的变化范围，不是累计路程或实时跟踪误差。
                span = [b-a for a, b in zip(low[key], high[key])]
                movement = ('最大关节变化 %.3f°' % math.degrees(max(span)) if key == 'joints' else
                            'XYZ变化范围(mm)=' + str([round(s*1000, 2) for s in span]))
                print('  %s: %.2fs前 %s %s' % (key, time.monotonic()-stamp, info, movement), flush=True)
        time.sleep(2)
