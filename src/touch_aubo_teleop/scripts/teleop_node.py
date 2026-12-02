#!/usr/bin/env python3
"""旧版分段位置跟随节点；用于对比分段执行与连续伺服，MoveIt 后端仅支持仿真。"""
import copy
import math
import sys
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from touch_aubo_teleop.msg import MasterState
from touch_aubo_teleop.mapping import PositionMapper, vector


def xyz(pose):
    """提取以米为单位的位置三元组，不使用主手姿态。"""
    return (pose.position.x, pose.position.y, pose.position.z)


class Teleop:
    """接收主手输入，映射目标后通过 mock 状态或 MoveIt 分段轨迹执行。"""
    def __init__(self):
        # ROS 订阅、看门狗和主循环可能并发访问状态，用可重入锁保护会话状态。
        self.lock = threading.RLock()
        self.mapper = PositionMapper(**rospy.get_param('~mapping', {}))
        self.timeout = float(rospy.get_param('~input_timeout', 0.25))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('input_timeout must be positive')
        self.velocity_scaling = float(rospy.get_param('~velocity_scaling', 1.0))
        self.acceleration_scaling = float(rospy.get_param('~acceleration_scaling', 1.0))
        if not all(math.isfinite(x) and 0 < x <= 1 for x in
                   (self.velocity_scaling, self.acceleration_scaling)):
            raise ValueError('Trajectory scaling must be in (0, 1]')
        # generation 是会话版本号：松键或故障后递增，使此前尚未完成的规划失效。
        self.sample, self.received, self.generation = None, 0.0, 0
        self.last_stamp = None
        self.client = None
        self.joint_received = 0.0
        self.backend = rospy.get_param('~backend', 'mock')
        self.target_pub = rospy.Publisher('/teleop/target', PoseStamped, queue_size=1)
        self.pose_pub = rospy.Publisher('/teleop/slave_pose', PoseStamped, queue_size=1)
        self.status_pub = rospy.Publisher('/teleop/status', String, queue_size=1, latch=True)
        self.status = ''
        # 下面的初始位姿仅供无机械臂模型的 mock 后端使用。
        self.pose = PoseStamped()
        self.pose.header.frame_id = 'base_link'
        self.pose.pose.position.x = 0.3
        self.pose.pose.position.z = 0.4
        self.pose.pose.orientation.w = 1.0
        if self.backend == 'moveit_sim':
            self.setup_moveit()
        elif self.backend != 'mock':
            raise ValueError('backend must be mock or moveit_sim')
        self.sub = rospy.Subscriber('/teleop/master', MasterState, self.master_cb, queue_size=1)
        rospy.on_shutdown(self.shutdown)
        self.watch_thread = threading.Thread(target=self.watchdog, daemon=True)
        self.watch_thread.start()
        self.set_status('WAIT_RELEASE')

    def setup_moveit(self):
        """连接 MoveIt 仿真执行服务，并订阅从端关节状态检测反馈断流。"""
        import actionlib
        import moveit_commander
        from moveit_msgs.msg import ExecuteTrajectoryAction
        from sensor_msgs.msg import JointState
        # 验证 fake controller 配置，避免本节点直接用于未验证的实机从端。
        expected = 'moveit_fake_controller_manager/MoveItFakeControllerManager'
        if rospy.get_param('/move_group/moveit_controller_manager', '') != expected:
            raise RuntimeError('Only MoveIt fake simulation controllers are supported')
        moveit_commander.roscpp_initialize(sys.argv)
        self.robot = moveit_commander.RobotCommander()
        self.group = moveit_commander.MoveGroupCommander('manipulator_i5')
        self.group.set_pose_reference_frame(self.group.get_planning_frame())
        self.client = actionlib.SimpleActionClient('/execute_trajectory', ExecuteTrajectoryAction)
        if not self.client.wait_for_server(rospy.Duration(15)):
            raise RuntimeError('execute_trajectory action unavailable')
        self.joint_sub = rospy.Subscriber('/joint_states', JointState, self.joints_cb, queue_size=1)

    def joints_cb(self, msg):
        # 只接受包含全部受控关节且数值有限的反馈，避免残缺消息掩盖断流。
        required = set(self.group.get_active_joints())
        values = dict(zip(msg.name, msg.position))
        if required.issubset(values) and all(math.isfinite(values[n]) for n in required):
            with self.lock:
                self.joint_received = time.monotonic()

    def set_status(self, status):
        # 状态发生变化才发布日志，避免高频输出淹没异常信息。
        if status != self.status:
            self.status = status
            self.status_pub.publish(String(data=status))
            rospy.loginfo('teleop: %s', status)

    def stop_locked(self, reason):
        from actionlib_msgs.msg import GoalStatus
        self.mapper.stop()
        self.generation += 1
        # 只取消待执行或正在执行的目标；重复取消已完成目标会干扰 action 状态机。
        if self.client and self.client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE):
            self.client.cancel_goal()
        self.set_status(reason)

    def master_cb(self, msg):
        # ROS 时间检查发送时间，单调时钟检查接收间隔，两者承担不同的时效判断。
        now = time.monotonic()
        stamp = msg.header.stamp.to_sec()
        age = rospy.Time.now().to_sec() - stamp
        with self.lock:
            try:
                vector(xyz(msg.pose))
                # 同时拒绝错误坐标系、过旧/未来消息，以及时间戳重复或倒退的消息。
                valid = (msg.valid and msg.header.frame_id == 'touch_base' and
                         math.isfinite(age) and -0.05 <= age <= self.timeout and
                         (self.last_stamp is None or stamp > self.last_stamp))
            except ValueError:
                valid = False
            if not valid:
                self.sample = None
                self.stop_locked('INVALID_INPUT_WAIT_RELEASE')
                return
            was_pressed = self.sample is not None and self.sample.clutch
            self.last_stamp = stamp
            self.sample, self.received = copy.deepcopy(msg), now
            if not msg.clutch:
                # 在回调中立即处理松键，即使主循环仍阻塞在规划服务中也能取消执行。
                if was_pressed or self.mapper.active or self.mapper.release_required:
                    self.stop_locked('READY')
                self.mapper.release_required = False

    def watchdog(self):
        # 独立线程定期检测断流，不能依赖可能正在等待规划结果的主循环。
        while not rospy.is_shutdown():
            self.check_watchdog()
            time.sleep(0.02)

    def check_watchdog(self):
        """检测主手输入/关节反馈超时；停止后必须重新松键使能。"""
        with self.lock:
            if self.sample is not None and time.monotonic() - self.received > self.timeout:
                self.sample = None
                self.stop_locked('INPUT_TIMEOUT_WAIT_RELEASE')
            if (self.backend == 'moveit_sim' and self.mapper.active and
                    time.monotonic() - self.joint_received > 0.5):
                self.stop_locked('JOINT_TIMEOUT_WAIT_RELEASE')

    def shutdown(self):
        with self.lock:
            self.stop_locked('STOPPED')

    def execution_done(self, generation, state, result):
        # 旧会话的异步结果不应影响新会话；本会话执行失败时锁定直到松键。
        from actionlib_msgs.msg import GoalStatus
        from moveit_msgs.msg import MoveItErrorCodes
        with self.lock:
            if generation != self.generation or not self.mapper.active:
                return
            if (state != GoalStatus.SUCCEEDED or result is None or
                    result.error_code.val != MoveItErrorCodes.SUCCESS):
                self.stop_locked('EXECUTION_FAILED_WAIT_RELEASE')

    def run(self):
        """依次读取当前位姿、映射主手输入、规划并异步执行一段运动。"""
        from actionlib_msgs.msg import GoalStatus
        while not rospy.is_shutdown():
            if self.backend == 'moveit_sim':
                if time.monotonic() - self.joint_received > 0.5:
                    time.sleep(0.05)
                    continue
                current = self.group.get_current_pose()
            else:
                current = copy.deepcopy(self.pose)
            current.header.stamp = rospy.Time.now()
            self.pose_pub.publish(current)
            with self.lock:
                sample = self.sample
                fresh = sample is not None and time.monotonic() - self.received <= self.timeout
                target = None
                if fresh:
                    was_active = self.mapper.active
                    target = self.mapper.update(xyz(sample.pose), xyz(current.pose), sample.clutch)
                    if was_active and sample.clutch and not self.mapper.active:
                        self.stop_locked('MASTER_JUMP_WAIT_RELEASE')
                generation = self.generation
                if target is not None:
                    self.set_status('FOLLOWING')
                elif fresh and sample.clutch and self.status in ('READY', 'FOLLOWING', 'WAIT_RELEASE'):
                    self.set_status('WAIT_RELEASE')
            if target is None:
                time.sleep(0.02)
                continue
            goal_pose = copy.deepcopy(current)
            goal_pose.pose.position.x, goal_pose.pose.position.y, goal_pose.pose.position.z = target
            self.target_pub.publish(goal_pose)
            if self.backend == 'mock':
                with self.lock:
                    if generation == self.generation:
                        self.pose = goal_pose
                time.sleep(0.05)
                continue
            # 分段模式等待上一段结束才发下一段，因此每段起停会产生可感知的顿挫。
            # 默认启动已改用 sim_servo.cpp，本文件保留用于比较。
            if self.client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE, GoalStatus.PREEMPTING):
                time.sleep(0.005)
                continue
            if math.dist(target, xyz(current.pose)) < 0.0005:
                time.sleep(0.02)
                continue
            try:
                self.group.set_start_state_to_current_state()
                path, fraction = self.group.compute_cartesian_path(
                    [goal_pose.pose], 0.002, avoid_collisions=True)
                # 只接受完整的无碰撞笛卡尔路径；不执行仅完成部分距离的结果。
                if fraction < 0.999 or not path.joint_trajectory.points:
                    with self.lock:
                        self.stop_locked('NO_CARTESIAN_PATH_WAIT_RELEASE')
                    time.sleep(0.05)
                    continue
                # 即使末端距离很近，也拒绝相邻路径点发生明显关节跳变的逆解分支。
                points = path.joint_trajectory.points
                if any(max(abs(a-b) for a, b in zip(p.positions, q.positions)) > 0.15
                       for p, q in zip(points, points[1:])):
                    with self.lock:
                        self.stop_locked('JOINT_JUMP_WAIT_RELEASE')
                    continue
                # 为路径重新计算速度、加速度和时间；缩放比例不能等同于实际速度倍数。
                path = self.group.retime_trajectory(self.robot.get_current_state(), path,
                                                  velocity_scaling_factor=self.velocity_scaling,
                                                  acceleration_scaling_factor=self.acceleration_scaling)
                if (not path.joint_trajectory.points or
                        path.joint_trajectory.points[-1].time_from_start.to_sec() <= 0):
                    raise RuntimeError('Trajectory timing failed')
                from moveit_msgs.msg import ExecuteTrajectoryGoal
                with self.lock:
                    # 发送前复查会话版本与输入时效，丢弃规划期间发生松键或断流的路径。
                    if (generation == self.generation and self.mapper.active and self.sample and
                            self.sample.clutch and time.monotonic() - self.received <= self.timeout):
                        self.client.send_goal(ExecuteTrajectoryGoal(trajectory=path),
                                              done_cb=lambda state, result, g=generation:
                                              self.execution_done(g, state, result))
            except Exception as exc:
                rospy.logerr('Planning/execution error: %s', exc)
                with self.lock:
                    self.stop_locked('PLANNING_ERROR_WAIT_RELEASE')
            time.sleep(0.005)


if __name__ == '__main__':
    rospy.init_node('touch_aubo_teleop')
    try:
        Teleop().run()
    except rospy.ROSInterruptException:
        pass
