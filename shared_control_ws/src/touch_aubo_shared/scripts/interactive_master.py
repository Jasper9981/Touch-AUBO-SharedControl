#!/usr/bin/env python3
"""鼠标拖动主端模型末端：按下使能、松开停止；不连接硬件。"""
import sys
import threading
from pathlib import Path
import numpy as np
import rospy
import rospkg
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from touch_aubo_teleop.msg import MasterState
sys.path.insert(0,str(Path(__file__).resolve().parent))
from master_model import MasterModel
from control_axes import TASK_AXIS_CONTROLS

class InteractiveMaster:
    def __init__(self):
        resource=Path(rospkg.RosPack().get_path('omni_description'))/'urdf/omni.urdf'
        self.model=MasterModel(resource)
        self.lock=threading.Lock()
        self.desired=np.zeros(3);self.dragging=False;self.snap=False
        self.pub=rospy.Publisher('/teleop/master',MasterState,queue_size=1)
        self.joint_pub=rospy.Publisher('/shared/master_joint_states',JointState,queue_size=1)
        self.server=InteractiveMarkerServer('shared_master')
        marker=InteractiveMarker();marker.header.frame_id='touch_input';marker.name='master_handle'
        marker.description='X: right / Y: forward / Z: up; release mouse to stop'
        marker.scale=.13;marker.pose=self.make_pose(self.model.anchor)
        center=InteractiveMarkerControl();center.name='drag_tip';center.always_visible=True
        center.interaction_mode=InteractiveMarkerControl.MOVE_3D
        sphere=Marker();sphere.type=Marker.SPHERE;sphere.pose.orientation.w=1
        sphere.scale.x=sphere.scale.y=sphere.scale.z=.025
        sphere.color.r=.1;sphere.color.g=1;sphere.color.b=.25;sphere.color.a=1
        center.markers.append(sphere);marker.controls.append(center)
        # RViz 的平移轴沿控制器局部 X 轴，因此转向 Y/Z 时显式旋转该轴。
        for name,quaternion in TASK_AXIS_CONTROLS:
            control=InteractiveMarkerControl();control.name='move_'+name
            control.orientation.x,control.orientation.y,control.orientation.z,control.orientation.w=quaternion
            control.orientation_mode=InteractiveMarkerControl.FIXED
            control.interaction_mode=InteractiveMarkerControl.MOVE_AXIS
            marker.controls.append(control)
        self.server.insert(marker,self.feedback);self.server.applyChanges()
        rospy.loginfo('Drag the green Touch tip or XYZ arrows with RViz Interact. Mouse up stops following.')

    @staticmethod
    def make_pose(point):
        p=Pose();p.orientation.w=1;p.position.x,p.position.y,p.position.z=point;return p

    def feedback(self,msg):
        with self.lock:
            if msg.event_type==InteractiveMarkerFeedback.MOUSE_DOWN:
                self.dragging=True
            elif msg.event_type==InteractiveMarkerFeedback.POSE_UPDATE:
                point=np.array([msg.pose.position.x,msg.pose.position.y,msg.pose.position.z])
                if np.isfinite(point).all():
                    # 限制交互目标的总位移，真实输入仍来自有界 IK 后的 FK。
                    delta=point-self.model.anchor
                    self.desired=delta*min(1.,.22/max(np.linalg.norm(delta),1e-12))
            elif msg.event_type==InteractiveMarkerFeedback.MOUSE_UP:
                self.dragging=False;self.snap=True

    def run(self):
        rate=rospy.Rate(100)
        while not rospy.is_shutdown():
            with self.lock:
                dragging=self.dragging
                # 松键时停止模型求解，不在鼠标松开后继续追赶未达到的拖动目标。
                if dragging:
                    current=self.model.fk(self.model.q)-self.model.anchor
                    step=self.desired-current
                    step*=min(1.,.004/max(np.linalg.norm(step),1e-12))
                    actual=self.model.move(current+step)
                else:actual=self.model.fk(self.model.q)-self.model.anchor
                if self.snap:
                    self.desired=actual.copy()
                    self.server.setPose('master_handle',self.make_pose(self.model.anchor+actual))
                    self.server.applyChanges();self.snap=False
                joints=JointState();joints.header.stamp=rospy.Time.now()
                joints.name=['touch_'+j[0] for j in self.model.joints];joints.position=self.model.q.tolist()
                self.joint_pub.publish(joints)
                msg=MasterState();msg.header.stamp=joints.header.stamp;msg.header.frame_id='touch_input'
                msg.pose.orientation.w=1;msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=actual
                msg.valid=True;msg.clutch=dragging;self.pub.publish(msg)
            rate.sleep()

def main():
    rospy.init_node('interactive_master');InteractiveMaster().run()
if __name__=='__main__':main()
