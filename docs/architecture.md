# 接口与验证范围

## 数据流

Touch/OpenHaptics → MasterState → 相对位置映射 → 目标低通与速度反馈 → 阻尼雅可比逆解 → 关节限制和模型检查 → 仿真关节状态或 SDK 短批次。

主端只采集位置，姿态消息为占位单位四元数。从端姿态参考来自每次按键时的实际/仿真末端。接入姿态跟随需要额外采集和映射，不能通过简单解除腕部限制获得。

| 接口 | 用途 |
| --- | --- |
| touch_aubo_teleop/MasterState | 时间戳、touch_base、位置、离合、有效标记 |
| /teleop/master | 仿真主手输入 |
| /aubo_real/master | 真机入口重映射后的输入 |
| /aubo_real/joint_states、actual_pose | SDK 真实反馈，不能由命令队尾冒充 |
| /aubo_real/target | 人工映射目标，预览不发送运动 |
| /aubo_real/status、diagnostics | 会话、发送、就绪与停止诊断 |

两个包通过 catkin 导出的头文件与消息依赖连接，aubo_real_monitor 不再引用某个旧工作空间的绝对 include 路径。SDK 为显式外部依赖，不混入源码树。

## 测试层次

- 基础 CI：Python 语法、映射单元测试、shell 语法、XML 格式、包名和绝对用户路径检查；不连接 ROS 或硬件。
- 完整本机离线：真实 ROS 消息输入保护、滤波/限速/奇异位形与 AUBO 模型伺服；真机测试另含发送门控、安全输入、缓冲、停止归属、跨批次连续性和模型收敛。
- 本机端到端：RViz、USB、网络和真实 SDK 执行/停止需要人工设备验收。编译与离线测试通过不能替代此层。

此轮工程化不调整已验证的速度、增益、轴映射和控制方式；原工作空间未移动。包内测试保留原有测试数据和断言。运行日志、devel、build、厂商二进制和本机配置均被忽略。
