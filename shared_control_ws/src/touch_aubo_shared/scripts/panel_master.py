#!/usr/bin/env python3
"""二维鼠标面板＋高度滑块，输入仍经过 Omni 模型 IK/FK。全仿真。"""
import sys
from pathlib import Path
import tkinter as tk
import numpy as np
import rospy,rospkg
from sensor_msgs.msg import JointState
from touch_aubo_teleop.msg import MasterState
sys.path.insert(0,str(Path(__file__).resolve().parent))
from master_model import MasterModel
from control_axes import master_to_task, task_to_master

class PanelMaster:
    def __init__(self):
        self.model=MasterModel(Path(rospkg.RosPack().get_path('omni_description'))/'urdf/omni.urdf')
        self.scale=float(rospy.get_param('/shared_servo/mapping/scale',1.5))
        self.pub=rospy.Publisher('/teleop/master',MasterState,queue_size=1)
        self.joints=rospy.Publisher('/shared/master_joint_states',JointState,queue_size=1)
        self.root=tk.Tk();self.root.title('仿真主手：平面拖动与高度控制')
        self.enabled=tk.BooleanVar(value=False);self.z=tk.DoubleVar(value=0);self.xy=np.zeros(2)
        self.planar_range=.42 if self.scale>2 else .25
        tk.Label(self.root,text='① 开启跟随  ② X左右 / Y前后  ③ Z上下',font=('',12)).pack(padx=10,pady=8)
        tk.Label(self.root,text='右为+X，面板上方为+Y（向前），高度上方为+Z。').pack()
        controls=tk.Frame(self.root);controls.pack(padx=10,pady=5)
        self.canvas=tk.Canvas(controls,width=460,height=460,bg='#202830');self.canvas.pack(side='left')
        self.canvas.bind('<Button-1>',self.drag);self.canvas.bind('<B1-Motion>',self.drag)
        tk.Scale(controls,label='Z 上/下\n（cm）',from_=12,to=-12,resolution=.2,orient='vertical',length=400,variable=self.z).pack(side='left',padx=8)
        tk.Checkbutton(self.root,text='跟随使能（开启后松开鼠标仍保持当前目标）',variable=self.enabled).pack()
        buttons=tk.Frame(self.root);buttons.pack(pady=6)
        tk.Button(buttons,text='停止跟随',command=lambda:self.enabled.set(False),bg='#efb0a0').pack(side='left',padx=10)
        tk.Button(buttons,text='关闭使能并回中',command=self.center).pack(side='left',padx=10)
        self.status=tk.Label(self.root,text='');self.status.pack(pady=5)
        self.root.protocol('WM_DELETE_WINDOW',self.close)
        self.root.bind('<Escape>',lambda event:self.enabled.set(False))
        self.root.after(10,self.tick)
    def drag(self,event):
        self.xy=np.clip(np.array([event.x-230,230-event.y])/ (200./self.planar_range),-self.planar_range,self.planar_range)
    def center(self):
        self.enabled.set(False);self.xy[:]=0;self.z.set(0)
    def close(self):
        self.enabled.set(False);self.publish(False);rospy.signal_shutdown('panel closed');self.root.destroy()
    def publish(self,enabled):
        q=self.model.q;actual=self.model.fk(q)-self.model.anchor
        stamp=rospy.Time.now();j=JointState();j.header.stamp=stamp
        j.name=['touch_'+v[0] for v in self.model.joints];j.position=q.tolist();self.joints.publish(j)
        msg=MasterState();msg.header.stamp=stamp;msg.header.frame_id='touch_input';msg.valid=True
        msg.pose.orientation.w=1;msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=actual;msg.clutch=enabled
        self.pub.publish(msg);return master_to_task(actual,self.scale)
    def tick(self):
        if rospy.is_shutdown():self.root.destroy();return
        delta=np.array([self.xy[0],self.xy[1],self.z.get()/100.])
        desired=task_to_master(delta,self.scale)
        current=self.model.fk(self.model.q)-self.model.anchor;step=desired-current
        step*=min(1.,.004/max(np.linalg.norm(step),1e-12));self.model.move(current+step)
        actual=self.publish(self.enabled.get())
        c=self.canvas;c.delete('all')
        c.create_line(30,230,430,230,fill='#8c9caa',arrow=tk.LAST);c.create_text(420,250,text='+X 右',fill='white')
        c.create_line(230,430,230,30,fill='#8c9caa',arrow=tk.LAST);c.create_text(270,25,text='+Y 前',fill='white')
        for p,color in [(delta,'#66b9ff'),(actual,'#6aee9c')]:
            x,y=230+(200./self.planar_range)*p[0],230-(200./self.planar_range)*p[1];c.create_oval(x-6,y-6,x+6,y+6,fill=color,outline=color)
        c.create_text(230,440,text=f'蓝：操作目标   绿：主臂模型实际位移   范围约 ±{self.planar_range*100:.0f} cm',fill='white')
        self.status.config(text=('正在跟随' if self.enabled.get() else '未使能：从臂停止')+'  X/Y/Z = '+', '.join(f'{v*100:.1f}' for v in actual)+' cm')
        self.root.after(10,self.tick)

def main():
    rospy.init_node('panel_master',disable_signals=True);PanelMaster().root.mainloop()
if __name__=='__main__':main()
