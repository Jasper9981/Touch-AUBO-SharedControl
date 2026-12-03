# Touch–AUBO Teleoperation

真实 Touch 主手控制 AUBO-i5 的 ROS Noetic 工程，支持仿真从臂与真机从臂。两个运行模式已由用户验证跟随效果；深度强化学习共享控制全仿真项目位于 `shared_control_ws/`，独立构建与启动。

## 工程结构

```text
src/
  touch_aubo_teleop/   # Touch 采集、消息、位置映射、连续运动学仿真
  aubo_real_monitor/   # SDK 只读监视、目标预览、连续/分段真机跟随
scripts/              # 构建、启动、诊断与离线检查
config/               # 本机路径配置模板（local.env 不入库）
docs/                 # 安装、接口、运行与验证说明
.github/workflows/    # 无硬件基础检查
```

配置分别在两个包的 `config/`，launch 在各包的 `launch/`，测试在各包的 `test/`。SDK、机器人网格、构建产物和日志不入库。仓库可放在任意目录；原来的两个已验证工作空间不依赖本仓库重构，不需迁移。

## 环境与构建

使用 Ubuntu 20.04、ROS Noetic、MoveIt、AUBO 模型资源；真实主手还需安装 OpenHaptics，真机从臂还需安装厂商 SDK。

```bash
git clone https://github.com/Jasper9981/Touch-AUBO-SharedControl.git
cd Touch-AUBO-SharedControl
cp config/local.env.example config/local.env
# 编辑 config/local.env，填写本机 AUBO_MODEL_ROOT 和 AUBO_SDK_ROOT
./scripts/build.sh          # 默认构建真实 Touch + 仿真从臂
./scripts/build.sh --real   # 同时构建真机 SDK 节点
```

没有 OpenHaptics 的开发环境可用 `./scripts/build.sh --mock-only`，启动时指定 `master:=mock`。详细依赖与构建选项见 [安装说明](docs/setup.md)。

## 真实主手 → 仿真从臂

```bash
./scripts/sim.sh
```

先松开按键，再按住 Touch 按键 1 移动。使用端口 `11311`，从臂位置连续跟随，末端保持会话开始时的姿态。详见 [仿真说明](docs/simulation.md)。

## 真实主手 → 真实从臂

```bash
./scripts/check_connection.sh
./scripts/real_monitor.sh                 # 只读真实反馈
./scripts/real_follow.sh                  # 默认目标预览，不发送运动
```

确认反馈与目标方向后，退出预览，再显式允许运动：

```bash
./scripts/real_follow.sh motion_enabled:=true
```

默认机器人 `192.168.10.2:8899`，ROS 端口 `11312`。真机连续模式位移比例 1.0、目标会话半径 10 cm，关节速度 0.08 rad/s、加速度 0.15 rad/s²。程序不自动上电、不清除报警、不修改已有工具负载和 TCP。软件停止不能替代示教器急停。详见 [真机说明](docs/real_robot.md)。

## 验证

```bash
./scripts/check.sh           # Python 语法、映射单元测试、XML、shell 语法与路径约束
./scripts/test.sh            # 构建后的 ROS 消息保护与模型伺服离线测试
./scripts/test.sh --real     # 再检查真机发送门控与连续发送策略
```

CI 仅运行不依赖 ROS、硬件和专有 SDK 的基础检查；完整编译和模型测试在配齐依赖的本机执行。此次工程整理在新目录完成编译与离线回归；重构后的 GUI 和硬件入口未重新做端到端验收。验证范围见 [接口与验证](docs/architecture.md)。

## 深度强化学习共享控制（全仿真）

```bash
./scripts/build.sh --mock-only   # 已构建过根工作空间可跳过
cd shared_control_ws
./build.sh
./start_sim.sh scenario:=multi method:=rule scene_seed:=42
```

三球大致共线：起点 → 球1/2间中间点1 → 球2/3间中间点2 → 末端终点；全长40 cm。桌面碰撞检查保留。使用 ROS 端口11313，不启动真实硬件。详见 [共享控制说明](shared_control_ws/README.md)和[当前在线实验](shared_control_ws/docs/在线实验操作.md)。历史训练结果与当前在线场景分开说明，不能把旧模型结果视为新场景验证。
