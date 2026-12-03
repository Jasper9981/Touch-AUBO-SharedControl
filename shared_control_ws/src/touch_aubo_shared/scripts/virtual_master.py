#!/usr/bin/env python3
"""纯虚拟主手：不读取 USB 或硬件；发布与原主手一致的相对位置/离合消息。"""
import math
import rospy
import rospkg
import numpy as np
from pathlib import Path
from sensor_msgs.msg import JointState
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from master_model import MasterModel
from touch_aubo_teleop.msg import MasterState

def main():
    rospy.init_node('virtual_master')
    pub=rospy.Publisher('/teleop/master',MasterState,queue_size=1)
    resource=Path(rospkg.RosPack().get_path('omni_description'))/'urdf/omni.urdf'
    model=MasterModel(resource)
    joint_pub=rospy.Publisher('/shared/master_joint_states',JointState,queue_size=1)
    rate=rospy.Rate(100);start=rospy.Time.now().to_sec()
    pattern=rospy.get_param('~pattern','straight')
    if pattern not in ['straight','wave']:raise ValueError('pattern must be straight or wave')
    scale=float(rospy.get_param('/shared_servo/mapping/scale',1.5))
    goal=rospy.get_param('/shared_servo/task/multi_goal_offset',[0,.4,0]) if rospy.get_param('/shared_servo/scenario','single')=='multi' else rospy.get_param('/shared_servo/task/goal_offset',[0,.24,0])
    while not rospy.is_shutdown():
        elapsed=rospy.Time.now().to_sec()-start
        msg=MasterState();msg.header.stamp=rospy.Time.now();msg.header.frame_id='touch_input'
        msg.valid=True;msg.pose.orientation.w=1
        msg.clutch=elapsed>1.5
        # 一个持续使能会话内往返，不反复重新锚定，防止每轮运动累积漂移。
        t=max(0.,elapsed-1.5)%12
        fraction=min(1.,t/1.4) if t<6 else max(0.,1-(t-6)/1.4)
        msg.pose.position.x=float(goal[1])/scale*fraction  # 与当前任务的前向终点一致。
        if pattern=='wave':
            msg.pose.position.z=.012*math.sin(2*t)*fraction
            msg.pose.position.y=.01*math.sin(3*t)*fraction
        actual=model.move(np.array([msg.pose.position.x,msg.pose.position.y,msg.pose.position.z]))
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=actual
        joints=JointState();joints.header.stamp=msg.header.stamp
        joints.name=['touch_'+joint[0] for joint in model.joints];joints.position=model.q.tolist()
        joint_pub.publish(joints)
        pub.publish(msg);rate.sleep()
if __name__=='__main__':main()
