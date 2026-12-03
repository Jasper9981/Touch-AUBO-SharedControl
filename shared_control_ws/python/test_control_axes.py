"""离线核对面板操作、主模型显示、交互箭头与既有从端映射的一致性。"""
from pathlib import Path
import sys
import ast
import re
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/touch_aubo_shared/scripts'))
from control_axes import MASTER_TO_TASK, master_to_task, task_to_master, TASK_AXIS_CONTROLS
from master_model import MasterModel, rotation

class AxesTests(unittest.TestCase):
    def test_all_input_publishers_match_receiver_frame(self):
        package=ROOT/'src/touch_aubo_shared'
        receiver=(package/'src/shared_servo.cpp').read_text()
        expected=re.search(r'msg->header.frame_id != "([^"]+)"',receiver).group(1)
        self.assertEqual(expected,'touch_input')
        for name in ['panel_master.py','interactive_master.py','virtual_master.py','input_trace.py']:
            tree=ast.parse((package/'scripts'/name).read_text())
            frames=[node.value.value for node in ast.walk(tree)
                    if isinstance(node,ast.Assign) and isinstance(node.value,ast.Constant)
                    and any(isinstance(target,ast.Attribute) and target.attr=='frame_id'
                            for target in node.targets)]
            self.assertTrue(frames,name)
            self.assertTrue(all(frame==expected for frame in frames),(name,frames,expected))
        urdf=ET.parse(package/'config/virtual_touch.urdf').getroot()
        self.assertIsNotNone(urdf.find("link[@name='"+expected+"']"))

    def test_release_direction_mapping(self):
        # 水平两轴相对于旧映射反转，竖直方向保持不变。
        np.testing.assert_allclose(master_to_task([.001,.002,.003]), [.0045,.0015,.003])
        np.testing.assert_allclose(task_to_master([.0045,.0015,.003]), [.001,.002,.003])

    def test_installed_master_rotation_matches_slave_mapping(self):
        urdf=ET.parse(ROOT/'src/touch_aubo_shared/config/virtual_touch.urdf').getroot()
        angles=np.fromstring(urdf.find("joint[@name='virtual_touch_mount']/origin").get('rpy'),sep=' ')
        r=rotation([0,0,1],angles[2])@rotation([0,1,0],angles[1])@rotation([1,0,0],angles[0])
        np.testing.assert_allclose(r,MASTER_TO_TASK,atol=1e-12)
        upright=urdf.find("joint[@name='virtual_touch_upright']/origin")
        a=np.fromstring(upright.get('rpy'),sep=' ')
        correction=rotation([0,0,1],a[2])@rotation([0,1,0],a[1])@rotation([1,0,0],a[0])
        np.testing.assert_allclose(r@correction,rotation([0,0,1],np.pi/2),atol=1e-12)
        mount=urdf.find("joint[@name='virtual_touch_mount']/origin")
        self.assertLess(abs(np.fromstring(mount.get('xyz'),sep=' ')[2]),1e-5)

        config=yaml.safe_load((ROOT/'src/touch_aubo_shared/config/teleop.yaml').read_text())['mapping']
        expected=np.zeros((3,3))
        for i,(axis,sign) in enumerate(zip(config['axes'],config['signs'])):expected[i,axis]=sign
        np.testing.assert_array_equal(expected,MASTER_TO_TASK)
    def test_both_signs_of_each_axis_through_model_fk(self):
        for axis in range(3):
            for sign in [-1,1]:
                model=MasterModel(ROOT/'src/omni_description/urdf/omni.urdf')
                command=np.zeros(3);command[axis]=sign*.015
                actual=model.move(task_to_master(command))
                mapped=master_to_task(actual)
                np.testing.assert_allclose(mapped,command,atol=2e-5)
                np.testing.assert_allclose(MASTER_TO_TASK@actual,mapped/1.5,atol=1e-12)
    def test_interactive_arrows_point_in_task_axes(self):
        for i,(_,quaternion) in enumerate(TASK_AXIS_CONTROLS):
            x,y,z,w=quaternion
            first_column=np.array([1-2*(y*y+z*z),2*(x*y+z*w),2*(x*z-y*w)])
            np.testing.assert_allclose(MASTER_TO_TASK@first_column,np.eye(3)[:,i],atol=1e-12)
    def test_default_camera_screen_right_is_positive_x(self):
        view=yaml.safe_load((ROOT/'src/touch_aubo_shared/config/shared.rviz').read_text())['Visualization Manager']['Views']['Current']
        yaw=view['Yaw'];right=np.array([-np.sin(yaw),np.cos(yaw),0])
        np.testing.assert_allclose(right,[1,0,0],atol=1e-12)

if __name__=='__main__':unittest.main(verbosity=2)
