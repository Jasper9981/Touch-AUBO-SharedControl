# 仿真从臂

主手是真实 Touch，从臂是基于 AUBO-i5 模型的运动学仿真，不启动真机 SDK。不是 Gazebo 动力学或接触仿真。

```bash
./scripts/build.sh
./scripts/sim.sh
./scripts/diagnostics.sh sim
```

按键 1 是离合/使能：启动时先松开，再按住移动；松键停止跟随，下次按下重新记录主从锚点。位置单位米；当前映射为 XYZ ← 主手 ZXY，符号 [1,1,1]（已按实测反馈校正左右/前后，上下不变），比例 1.5，目标半径 25 cm。固定末端姿态不是锁死某个关节，六关节共同参与雅可比逆解。

`src/touch_aubo_teleop/config/teleop.yaml` 控制映射、目标滤波、笛卡尔速度、关节速度和加速度。当前约 100 Hz 更新，阻尼逆解并保留跨周期速度；模型碰撞与关节限位检查通过后才提交候选关节状态。

默认 `control_mode:=servo`；旧分段模式可通过 `control_mode:=segmented` 选择。没有 Touch 设备时使用 `master:=mock`。两种输入/控制模式互斥，只保留一个仿真关节状态源。

ROS master 为本机 11311；关键话题为 `/teleop/master`、`/teleop/slave_pose`、`/teleop/target`、`/teleop/status` 和 `/joint_states`。仿真与真机脚本隔离 ROS master，但不能同时占用同一台 Touch。
