# Touch–AUBO 主从控制：仿真从臂与真机从臂

本仓库存放两个已由用户实际验证跟随效果的项目，主端均使用真实 Touch。两种从端独立启动、独立配置；不包含深度强化学习共享控制实验工程。

| 项目 | 主端 | 从端 | 说明 |
| --- | --- | --- | --- |
| [master_slave_ws](master_slave_ws/README.md) | Touch 实机 | AUBO-i5 运动学仿真 | 连续位置跟随，RViz 显示，固定末端姿态 |
| [aubo_real_ws](aubo_real_ws/README.md) | Touch 实机 | AUBO 真机 | 连续 TCP–CAN 跟随，默认预览；保留旧分段模式 |

## 一、真实主手 → 仿真从臂

```bash
/home/lu/master_slave_ws/start_sim.sh
```

先松开使能键，再按住 Touch 按键 1 移动。主端相对位置映射为从端位置，末端保持会话开始时的姿态。ROS master 为 `11311`。

## 二、真实主手 → 真实从臂

当前控制柜地址为 `192.168.10.2:8899`。先检查有线网卡路由和网络，再启动默认预览：

```bash
/home/lu/aubo_real_ws/check_connection.sh
/home/lu/aubo_real_ws/start_follow.sh
```

默认 `motion_enabled=false`，只显示真实反馈与映射目标。退出预览后，显式开启运动：

```bash
/home/lu/aubo_real_ws/start_follow.sh motion_enabled:=true
```

先松键，再按住 Touch 按键 1。当前连续模式位移比例 1.0、会话半径 10 cm，关节速度上限 0.08 rad/s、加速度上限 0.15 rad/s²。用户已确认跟随效果良好；软件停止延迟未定量测量。ROS master 为 `11312`。

程序保留控制柜已有工具负载和 TCP 设置，不自动上电、不清除报警。夹爪和六维力传感器功能未接入，模型未包含其附件碰撞几何。松键或输入超时会阻止新命令并请求停止；通信停止不能替代示教器急停。

旧分段模式可用于回退：

```bash
/home/lu/aubo_real_ws/start_follow.sh control_mode:=segmented motion_enabled:=true
```

两种项目不要同时采集同一台 Touch；真机模式不要与其他机械臂运动驱动同时运行。

## 依赖、构建与离线检查

环境为 Ubuntu / ROS Noetic / MoveIt / OpenHaptics 与本机原 AUBO SDK。此仓库仅含源码、配置、启动脚本和测试，不含 SDK 动态库、机器人网格、构建产物、运行日志或采集数据。

脚本仍使用本机路径 `/home/lu`；迁移电脑时需调整路径，并准备原 AUBO 模型资源及 SDK。真机工程复用仿真工程中的 Touch 消息、采集程序与伺服数学函数，因此先构建仿真工程：

```bash
source /opt/ros/noetic/setup.bash
cd /home/lu/master_slave_ws
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j2
source devel/setup.bash
cd /home/lu/aubo_real_ws
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j2
```

离线检查入口：

```bash
/home/lu/master_slave_ws/test_servo.sh
/home/lu/aubo_real_ws/devel/lib/aubo_real_monitor/test_command_gate
/home/lu/aubo_real_ws/test_continuous.sh
```

完整参数、接口、模型范围与网络排查见两个项目各自的 README。离线测试不能代替实际硬件验收。

## 源码同步

本仓库是原始工作空间的源码快照，不替代正在运行的工作空间。`.workspace-sources.json` 列出同步文件；`tools/sync_workspace.py` 只同步上述两个项目。

```bash
python3 tools/sync_workspace.py
python3 tools/sync_workspace.py --check
```

远程仓库：[Jasper9981/Touch-AUBO-SharedControl](https://github.com/Jasper9981/Touch-AUBO-SharedControl)。`tools/publish.sh` 使用普通 Git 推送，不强制覆盖远程历史。
