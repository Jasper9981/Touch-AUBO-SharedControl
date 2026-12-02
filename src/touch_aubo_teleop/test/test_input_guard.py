"""用真实 ROS 消息类测试旧分段节点的输入保护，无需 ROS master 或硬件。"""
import importlib.util
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch

import rospy
from touch_aubo_teleop.mapping import PositionMapper
from touch_aubo_teleop.msg import MasterState

path = Path(__file__).resolve().parents[1] / 'scripts' / 'teleop_node.py'
spec = importlib.util.spec_from_file_location('teleop_node', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class GuardTests(unittest.TestCase):
    def setUp(self):
        # 跳过会建立 ROS 通信的构造函数，只初始化回调需要的状态和模拟客户端。
        self.node = module.Teleop.__new__(module.Teleop)
        n = self.node
        n.lock = threading.RLock()
        n.mapper = PositionMapper()
        n.timeout, n.sample, n.received = 0.25, None, 0
        n.generation, n.last_stamp = 0, None
        n.client, n.status_pub = Mock(), Mock()
        n.client.get_state.return_value = 1  # action 状态 ACTIVE，表示存在可取消的执行目标。
        n.status, n.backend, n.joint_received = '', 'mock', 0
        self.clock = patch.object(rospy.Time, 'now', return_value=rospy.Time.from_sec(100))
        self.clock.start()
        self.log = patch.object(rospy, 'loginfo')
        self.log.start()

    def tearDown(self):
        self.clock.stop()
        self.log.stop()

    def msg(self, stamp=100, clutch=False, valid=True):
        msg = MasterState()
        msg.header.stamp = rospy.Time.from_sec(stamp)
        msg.header.frame_id = 'touch_base'
        msg.valid, msg.clutch = valid, clutch
        return msg

    def test_release_cancels_and_invalidates_inflight_plan(self):
        self.node.master_cb(self.msg())
        self.node.client.cancel_goal.assert_called_once()
        self.assertEqual(self.node.generation, 1)
        self.assertFalse(self.node.mapper.release_required)

    def test_continuous_released_samples_do_not_repeat_cancel(self):
        self.node.master_cb(self.msg())
        self.node.master_cb(self.msg(stamp=100.01))
        self.node.master_cb(self.msg(stamp=100.02))
        self.node.client.cancel_goal.assert_called_once()
        self.assertEqual(self.node.generation, 1)

    def test_completed_goal_is_not_cancelled(self):
        from actionlib_msgs.msg import GoalStatus
        self.node.client.get_state.return_value = GoalStatus.SUCCEEDED
        self.node.master_cb(self.msg())
        self.node.client.cancel_goal.assert_not_called()

    def test_preempting_goal_is_not_cancelled_again(self):
        from actionlib_msgs.msg import GoalStatus
        self.node.client.get_state.return_value = GoalStatus.PREEMPTING
        self.node.master_cb(self.msg())
        self.node.client.cancel_goal.assert_not_called()

    def test_invalid_and_delayed_input_latches(self):
        for msg in (self.msg(valid=False), self.msg(stamp=99), self.msg(stamp=101)):
            self.node.master_cb(msg)
            self.assertIsNone(self.node.sample)
            self.assertTrue(self.node.mapper.release_required)

    def test_replayed_input_rejected(self):
        self.node.master_cb(self.msg())
        self.node.master_cb(self.msg())
        self.assertIsNone(self.node.sample)
        self.assertTrue(self.node.mapper.release_required)

    def test_watchdog_and_reconnect_held(self):
        self.node.master_cb(self.msg())
        self.node.mapper.active = True
        self.node.received = time.monotonic() - 1
        self.node.check_watchdog()
        self.assertEqual(self.node.status, 'INPUT_TIMEOUT_WAIT_RELEASE')
        self.node.master_cb(self.msg(stamp=100.01, clutch=True))
        self.assertIsNone(self.node.mapper.update((0, 0, 0), (0.3, 0, 0.4), True))

    def test_joint_feedback_timeout_cancels(self):
        self.node.backend = 'moveit_sim'
        self.node.mapper.active = True
        self.node.check_watchdog()
        self.assertEqual(self.node.status, 'JOINT_TIMEOUT_WAIT_RELEASE')
        self.node.client.cancel_goal.assert_called_once()

    def test_execution_failure_latches(self):
        from actionlib_msgs.msg import GoalStatus
        self.node.mapper.active = True
        self.node.execution_done(0, GoalStatus.ABORTED, None)
        self.assertTrue(self.node.mapper.release_required)
        self.assertEqual(self.node.status, 'EXECUTION_FAILED_WAIT_RELEASE')

    def test_old_execution_callback_cannot_stop_new_session(self):
        from actionlib_msgs.msg import GoalStatus
        self.node.mapper.active = True
        self.node.generation = 2
        self.node.execution_done(1, GoalStatus.ABORTED, None)
        self.assertTrue(self.node.mapper.active)
        self.node.client.cancel_goal.assert_not_called()


if __name__ == '__main__':
    unittest.main()
