#!/usr/bin/env python3
"""记录或原速重放主端输入。重放刷新消息时间戳，不改变位置及离合数据。"""
import csv,hashlib,sys,time
from pathlib import Path
import numpy as np
import rospy,rospkg
from touch_aubo_teleop.msg import MasterState
from sensor_msgs.msg import JointState
sys.path.insert(0,str(Path(__file__).resolve().parent))
from master_model import MasterModel

def main():
    rospy.init_node('master_trace')
    mode=rospy.get_param('~mode','record');path=Path(rospy.get_param('~file'))
    if mode=='record':
        path.parent.mkdir(parents=True,exist_ok=True)
        stream=path.open('x');writer=csv.writer(stream);writer.writerow(['t','x','y','z','clutch','valid'])
        start=time.monotonic()
        def sample(msg):
            p=msg.pose.position;writer.writerow([time.monotonic()-start,p.x,p.y,p.z,int(msg.clutch),int(msg.valid)]);stream.flush()
        rospy.Subscriber('/teleop/master',MasterState,sample,queue_size=1000)
        rospy.on_shutdown(stream.close);rospy.spin();return
    if mode!='replay':raise ValueError('mode must be record/replay')
    rows=list(csv.DictReader(path.open()))
    if not rows:raise ValueError('Empty input trace')
    if any(not np.isfinite([float(r[k]) for k in ['t','x','y','z']]).all() for r in rows):raise ValueError('Invalid trace')
    if any(float(b['t'])<float(a['t']) for a,b in zip(rows,rows[1:])):raise ValueError('Trace timestamps out of order')
    rospy.loginfo('REPLAY same input sha256=%s',hashlib.sha256(path.read_bytes()).hexdigest())
    pub=rospy.Publisher('/teleop/master',MasterState,queue_size=1)
    joints=rospy.Publisher('/shared/master_joint_states',JointState,queue_size=1)
    model=MasterModel(Path(rospkg.RosPack().get_path('omni_description'))/'urdf/omni.urdf')
    def send(row,release=False):
        delta=np.array([float(row[k]) for k in ['x','y','z']]);model.move(delta)
        msg=MasterState();msg.header.stamp=rospy.Time.now();msg.header.frame_id='touch_input'
        msg.pose.orientation.w=1;msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=delta
        msg.valid=bool(int(row['valid']));msg.clutch=False if release else bool(int(row['clutch']));pub.publish(msg)
        j=JointState();j.header.stamp=msg.header.stamp;j.name=['touch_'+v[0] for v in model.joints];j.position=model.q.tolist();joints.publish(j)
    # 确保订阅者先收到松键；每种方法从相同初始从臂状态重新启动。
    until=time.monotonic()+1.5
    while not rospy.is_shutdown() and time.monotonic()<until:send(rows[0],True);rospy.sleep(.01)
    start=time.monotonic();first=float(rows[0]['t'])
    for row in rows:
        if rospy.is_shutdown():return
        delay=float(row['t'])-first-(time.monotonic()-start)
        if delay>0:rospy.sleep(delay)
        send(row)
    while not rospy.is_shutdown():send(rows[-1],True);rospy.sleep(.01)
if __name__=='__main__':main()
