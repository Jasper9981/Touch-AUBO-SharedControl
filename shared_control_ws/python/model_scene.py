"""使用原 URDF 和 STL 生成离线模型示意；不用截图或生成式图像代替模型数据。"""
import os
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from environment import AuboEnv, ROOT
from master_model import rotation


def origin(element):
    transform = np.eye(4)
    if element is None:
        return transform
    xyz = np.fromstring(element.get('xyz','0 0 0'),sep=' ')
    rpy = np.fromstring(element.get('rpy','0 0 0'),sep=' ')
    transform[:3,3] = xyz
    transform[:3,:3] = (rotation([0,0,1],rpy[2]) @ rotation([0,1,0],rpy[1])
                        @ rotation([1,0,0],rpy[0]))
    return transform


def link_transforms(root, positions, base=None):
    joints = root.findall('joint')
    children = {j.find('child').get('link') for j in joints}
    roots = [link.get('name') for link in root.findall('link') if link.get('name') not in children]
    poses = {name: np.eye(4) if base is None else base.copy() for name in roots}
    pending = joints.copy()
    while pending:
        progress = False
        for joint in pending.copy():
            parent = joint.find('parent').get('link')
            if parent not in poses:
                continue
            local = origin(joint.find('origin'))
            if joint.get('type') != 'fixed':
                axis = np.fromstring(joint.find('axis').get('xyz','0 0 1'),sep=' ')
                move = np.eye(4)
                move[:3,:3] = rotation(axis,positions[joint.get('name')])
                local = local @ move
            poses[joint.find('child').get('link')] = poses[parent] @ local
            pending.remove(joint); progress = True
        if not progress:
            raise ValueError('URDF kinematic tree is disconnected')
    return poses


def stl_triangles(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I',data,80)[0] if len(data)>=84 else 0
    if len(data)==84+50*count:
        dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
        return np.frombuffer(data,dtype=dtype,count=count,offset=84)['vertices'].astype(float)
    vertices=[]
    for line in data.decode().splitlines():
        if line.strip().lower().startswith('vertex '):
            vertices.append(np.fromstring(line.strip()[7:],sep=' '))
    return np.asarray(vertices).reshape(-1,3,3)


def render_model_scene(scene, trace):
    root = ET.parse(ROOT/'models/aubo_i5.urdf').getroot()
    with AuboEnv() as env:
        obs = env.reset(seed=0,scenario='none')
        q = obs[7:13]*np.pi
        expected_tip = env.position()
    names=['shoulder_joint','upperArm_joint','foreArm_joint','wrist1_joint','wrist2_joint','wrist3_joint']
    poses = link_transforms(root,dict(zip(names,q)))
    if not np.allclose(poses['wrist3_Link'][:3,3],expected_tip,atol=1e-6):
        raise ValueError('Rendered FK differs from MoveIt model')
    fig=plt.figure(figsize=(11,7));ax=fig.add_subplot(111,projection='3d')
    asset_root=Path(os.environ.get('AUBO_MODEL_ROOT',str(ROOT.parent/'aubo_ws/src/aubo_robot/aubo_robot')))
    mesh_records=[]
    for urdf,transforms,robot in [(root,poses,'AUBO'),(ET.parse(ROOT/'src/omni_description/urdf/omni.urdf').getroot(),None,'Omni')]:
        if robot=='Omni':
            base=np.eye(4);base[:3,3]=[.25,.4,.55]
            transforms=link_transforms(urdf,dict(zip(['waist','shoulder','elbow','yaw','pitch','roll'],[0,.8,.2,6.28,.5,0])),base)
        for index,link in enumerate(urdf.findall('link')):
            geometry=link.find('collision') if robot=='AUBO' else link.find('visual')
            if geometry is None:
                geometry=link.find('visual')
            if geometry is None or geometry.find('geometry/mesh') is None:
                continue
            mesh=geometry.find('geometry/mesh');uri=mesh.get('filename')
            package,relative=uri.removeprefix('package://').split('/',1) if hasattr(str,'removeprefix') else uri[len('package://'):].split('/',1)
            path=(asset_root/package/relative if robot=='AUBO' else ROOT/'src/omni_description'/relative)
            triangles=stl_triangles(path)
            # 仅绘图抽稀；MoveIt 碰撞检测仍使用完整原始网格。
            step=1
            triangles=triangles[::step]
            scale=np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
            transform=transforms[link.get('name')] @ origin(geometry.find('origin'))
            points=(triangles*scale).reshape(-1,3) @ transform[:3,:3].T + transform[:3,3]
            faces=points.reshape(-1,3,3)
            color='#4c83ae' if index%2 else '#a8b8c5'
            if robot=='Omni':color='#7a67b0' if index%2 else '#bec6d1'
            from matplotlib.colors import to_rgb
            normals=np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])
            normals/=np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-12)
            light=np.array([.3,-.5,.8]);light/=np.linalg.norm(light)
            shades=.4+.6*np.abs(normals@light)
            colors=shades[:,None]*np.array(to_rgb(color))[None,:]
            ax.add_collection3d(Poly3DCollection(faces,facecolor=colors,edgecolor='none',alpha=1.,rasterized=True))
            mesh_records.append({'path':str(path),'render_stride':step})
    u,v=np.mgrid[0:2*np.pi:24j,0:np.pi:12j]
    for obj in scene['obstacles']:
        x,y,z,r=obj
        ax.plot_surface(x+r*np.cos(u)*np.sin(v),y+r*np.sin(u)*np.sin(v),z+r*np.cos(v),color='tomato',alpha=.5,linewidth=0)
    points=np.array([[float(row[a]) for a in 'xyz'] for row in trace])
    ax.plot(*points.T,color='#b65da8',lw=2,label='SAC 固定场景轨迹')
    ax.text(-.5,-.1,1.2,'AUBO-i5 初始姿态');ax.text(.22,.40,.9,'Omni 虚拟主端初始姿态')
    ax.set(xlim=(-.75,.6),ylim=(-.3,.8),zlim=(0,1.4),xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)')
    ax.set_box_aspect((1.35,1.1,1.4));ax.view_init(elev=22,azim=-55)
    ax.set_title('实际 URDF / STL 的离线模型展示（非 RViz 截图）');ax.legend(loc='upper left')
    return fig,mesh_records
