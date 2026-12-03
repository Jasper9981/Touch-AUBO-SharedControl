#!/usr/bin/env python3
"""按现有 Omni URDF 做正运动学与有界逆解；仿真输入来自模型末端而非独立动画。"""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from control_axes import MASTER_TO_TASK

def rotation(axis, angle):
    axis=np.asarray(axis);axis=axis/np.linalg.norm(axis)
    x,y,z=axis;skew=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+np.sin(angle)*skew+(1-np.cos(angle))*(skew@skew)

def values(element,key,default='0 0 0'):
    return np.fromstring(element.get(key,default),sep=' ')

class MasterModel:
    def __init__(self,path):
        root=ET.parse(path).getroot();self.joints=[]
        for joint in root.findall('joint'):
            o=joint.find('origin');xyz=values(o,'xyz');rpy=values(o,'rpy')
            transform=np.eye(4);transform[:3,3]=xyz
            transform[:3,:3]=rotation([0,0,1],rpy[2])@rotation([0,1,0],rpy[1])@rotation([1,0,0],rpy[0])
            limit=joint.find('limit')
            self.joints.append((joint.get('name'),transform,values(joint.find('axis'),'xyz'),float(limit.get('lower')),float(limit.get('upper'))))
        self.q=np.array([0,.8,.2,6.28,.5,0.]);self.anchor=self.fk(self.q)
        self.low=np.array([j[3] for j in self.joints[:3]])
        self.high=np.array([j[4] for j in self.joints[:3]])
    def fk(self,q):
        transform=np.eye(4)
        for value,(_,origin,axis,_,_) in zip(q,self.joints):
            move=np.eye(4);move[:3,:3]=rotation(axis,value);transform=transform@origin@move
        # 输出到主手输入坐标；模型本体在世界中保持水平安装。
        return MASTER_TO_TASK.T @ rotation([0,0,1], np.pi/2) @ transform[:3,3]
    def move(self,delta):
        target=self.anchor+delta
        def residual(x):
            q=self.q.copy();q[:3]=x;return self.fk(q)-target
        result=least_squares(residual,self.q[:3],bounds=(self.low+1e-6,self.high-1e-6),max_nfev=15)
        self.q[:3]=result.x
        return self.fk(self.q)-self.anchor
