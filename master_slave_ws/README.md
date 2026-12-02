# Touch 实机 → AUBO-i5 仿真主从控制

实现三维位置跟随，主手按键作为使能/离合开关，从端保持按键按下时的末端姿态。主手采集使用 OpenHaptics HDAPI，默认从端使用 C++ 连续仿真伺服：以 100 Hz 计算阻尼微分逆解，保留上周期速度，经过滤波和加速度限制后更新仿真关节状态，避免每段轨迹末尾停顿。旧的分段 MoveIt 执行模式保留用于对比。

这是运动学仿真，不包含 Gazebo 接触动力学、抓取、六自由度姿态跟随、双向力反馈或强化学习控制。连续模式在本地 MoveIt PlanningScene 中检查每次更新的关节边界、碰撞与必要的中间状态，并订阅 `/move_group/monitored_planning_scene` 同步场景。未加入场景的障碍物不会被检查，离散碰撞采样也不等于连续碰撞保证。

## 启动

已完成本工作空间的编译。在本机桌面终端执行：

```bash
/home/lu/master_slave_ws/start_sim.sh
```

该脚本加载本工作空间和 `/home/lu/aubo_ws` 的模型资源，启动 MoveIt、仿真关节状态、RViz、Touch 采集节点及主从节点。它不启动 AUBO 网络驱动，也不提供实机从端控制模式。MoveIt 后端只接受 fake controller 配置。RViz 使用本包的 `teleop.rviz`，直接显示 TF 驱动的实时模型，不叠加静止规划目标。

1. 确认 RViz 显示 AUBO，`/teleop/status` 为 `WAIT_RELEASE` 或 `READY`。
2. 启动后先松开主手按键，再按住 **按键 1**，缓慢移动主手。从端在保持姿态的同时移动位置。
3. 松开按键取消当前仿真运动。再次按下时以主手和从端当前位置重新对齐，不会将主手的绝对坐标直接发送给从端。
4. 先分别沿主手三个轴做小幅移动，在 RViz 中核对方向。映射尚未经过实物坐标标定。
5. Ctrl+C 退出。

如需用按键 2：

```bash
/home/lu/master_slave_ws/start_sim.sh clutch_button:=2
```

不连接 Touch 的软件演示（运行同一 AUBO 仿真链路）：

```bash
/home/lu/master_slave_ws/start_sim.sh master:=mock
```

不启动图形界面：追加 `rviz:=false`。模拟输入每 12 秒循环，其中先松键 2 秒、按住移动 8 秒、再松键 2 秒。运行真实主手时不要同时启动模拟输入，`/teleop/master` 应只有一个发布者。

对比旧的分段执行方式：

```bash
/home/lu/master_slave_ws/start_sim.sh control_mode:=segmented
```

默认 `control_mode:=servo`。连续模式只由 `sim_servo` 发布 `/joint_states`，旧模式只由 `joint_state_publisher` 发布，避免两个仿真状态源互相覆盖。切换模式前先退出上一次启动。

## 数据链路与参数

```text
Touch → HD 伺服线程采样 → 同步快照 → /teleop/master (100 Hz)
      → 按键/时效检查 → 相对位置映射 → 目标滤波
      → 连续微分逆解与加速度限制 → 碰撞检查
      → /joint_states (100 Hz) → TF / RViz 与从端状态反馈
```

主手位置由毫米转换为米。`MasterState` 将位置信息、按键和有效性放在同一条消息中，避免独立话题不同步。当前只使用位置，消息中的姿态固定为单位四元数，不代表测得的主手姿态。

`src/touch_aubo_teleop/config/teleop.yaml` 中的默认映射为：

```text
Δslave_x = -1.5 × Δtouch_z
Δslave_y = -1.5 × Δtouch_x
Δslave_z = +1.5 × Δtouch_y
```

默认每次按键会话的目标偏移半径为 25 cm。连续模式的目标滤波时间常数为 40 ms，位置误差增益为 8/s，末端指令速度上限为 0.8 m/s，关节速度上限为 2 rad/s，关节加速度上限为 6 rad/s²；若模型给出更低的关节限制，则使用较低限制。`velocity_scaling`、`acceleration_scaling` 对关节限制进一步缩放，当前均为 1.0。关节速度在周期之间延续，正常跟随时不会每段清零。松键停止会立即冻结仿真位置并清零速度。

`mapping.step: 0.05` 只对旧分段模式生效，连续模式直接跟踪映射目标。`servo` 配置只对连续模式生效。松键后重新按下可以重新定位主手。

主手数据超过 0.25 秒没有更新、消息无效或逐采样位置突跳时，停止并要求松键后重新使能。连续模式还会在碰撞、关节越界或控制循环严重超时时停止。旧分段模式另有从端反馈超时和过时规划取消机制。

100 Hz 是连续模式的期望更新频率，实际周期受系统调度与碰撞计算影响，不能据此声称实现了硬实时控制。RViz 目标刷新率为 60 Hz。

## 观察与排查

如感觉从端没有跟随，另开终端运行 `/home/lu/master_slave_ws/diagnose.sh`，再松键、按住按键 1 移动。诊断会显示输入有效性、按键状态、主手/目标/从端位置变化范围及关节变化。只有目标变化而从端与关节不变时，需排查执行或状态反馈；关节变化而画面不变时，需排查 RViz 显示。该工具只订阅消息，不发送运动指令。

另开终端：

```bash
source /home/lu/master_slave_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
rostopic echo /teleop/status
rostopic hz /teleop/master
rostopic echo /teleop/slave_pose
```

`/teleop/target` 是当前映射目标，`/teleop/slave_pose` 是读取到的从端位姿。

- `READY`：收到有效松键输入，可以按键跟随。
- `FOLLOWING`：映射已启用；是否有实际位移还取决于路径与执行结果。
- `WAIT_RELEASE` 或以 `WAIT_RELEASE` 结尾的状态：先松键；若原因持续出现，应检查日志。
- `NO_CARTESIAN_PATH_WAIT_RELEASE`：当前位姿附近无法得到完整无碰撞路径；松键、缩小主手位移后重试。
- `COLLISION_OR_LIMIT_WAIT_RELEASE`：连续模式检测到下一步会碰撞或越过关节边界；松键后换方向移动。
- `SERVO_OVERRUN_WAIT_RELEASE`：连续模式控制循环超过 50 ms；检查系统负载，松键后重试。
- Touch 初始化失败：先用已有 `TouchCheckup` 检查设备与驱动配置。采集节点不会安装驱动或自动执行标定。
- 提示标定未完成：先按设备工具的提示完成标定，再启动。当前采集程序只在 `HD_CALIBRATION_OK` 时发布有效数据。

## 构建与测试

```bash
source /opt/ros/noetic/setup.bash
cd /home/lu/master_slave_ws
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j2
catkin_make test_servo -j2
source devel/setup.bash
python3 -m unittest discover -s src/touch_aubo_teleop/test -v
./test_servo.sh
```

代码独立于旧主从工程，仅参考了本机 SDK 接口。仿真复用 AUBO 的 URDF/mesh；本包的 SRDF 由现有 AUBO-i5 配置派生，移除了与 URDF 根节点不匹配的旧 virtual joint，保留机械臂组、命名位姿与禁用碰撞对。

## 当前验证范围

原分段模式已经由本机实际操作确认可跟随；17 项 Python 回归测试继续保留。连续模式新增 4 项 C++ 测试，覆盖滤波、速度与加速度限制、奇异雅可比，以及实际 AUBO 模型下的 500 周期收敛、姿态保持、关节边界和碰撞检查。连续节点已编译，默认与旧模式的启动节点列表均已验证，确保只有一个仿真关节状态发布者。

当前 Codex 执行环境禁止创建网络套接字，无法启动 ROS master 或节点通信。连续模式尚需在本机终端重启后验证真实 Touch 操作下的动态顺滑程度、实际更新频率与停止延迟。
