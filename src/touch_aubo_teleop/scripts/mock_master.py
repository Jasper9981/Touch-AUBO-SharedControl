#!/usr/bin/env python3
"""模拟主手输入：无需 Touch 即可演示 ROS 链路，不访问真实触觉设备。"""
import math
import time
import rospy
from touch_aubo_teleop.msg import MasterState

rospy.init_node('mock_master')
pub = rospy.Publisher('/teleop/master', MasterState, queue_size=1)
start = time.monotonic()
rate = rospy.Rate(100)
while not rospy.is_shutdown():
    t = time.monotonic() - start
    # 12 秒为一个循环：先松键 2 秒，按住运动 8 秒，再松键 2 秒。
    phase = t % 12
    msg = MasterState()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = 'touch_base'
    msg.valid = True
    msg.clutch = 2 <= phase < 10
    msg.pose.orientation.w = 1
    # 按住期间沿主手 X 轴做正弦运动，振幅 15 毫米；下游负责坐标映射。
    msg.pose.position.x = 0.015 * math.sin(max(0, phase-2)*0.6) if msg.clutch else 0
    pub.publish(msg)
    rate.sleep()
