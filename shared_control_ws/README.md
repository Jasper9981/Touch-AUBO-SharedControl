> 仓库发布版：从仓库根目录先构建消息依赖 `./scripts/build.sh --mock-only`，再进入本目录执行 `./build.sh`。AUBO_MODEL_ROOT 从根 config/local.env 读取；Python 默认 python3，可用 SHARED_PYTHON 指定包含 numpy/scipy/torch 的解释器。原机绝对路径只保留在历史资料和来源记录中，不是运行入口。历史数据按原样保存，未重新标记为当前场景结果。

# Touch–AUBO 深度强化学习共享控制（独立全仿真项目）

主端为可交互 Omni/Touch 模型，从端使用真机项目相同来源的 AUBO-i5 模型。固定末端姿态，研究位置跟随下的共享避障。原来两个已验证的真实主手项目不修改。

## 毕业论文主线与前置审查

新的[毕业论文研究方案与可行性审查](docs/毕业论文研究方案与可行性审查.md)已结合当前40个障碍场景完成额外诊断，重点区分任务可行性、自主引导能力与学习仲裁。旧原型不直接冻结为最终论文方案。

## 建议从这里开始

1. [学习报告与图表](artifacts/defense_pilot_v1/学习报告.html)：已跑出的图、动画和结果。
2. [代码学习路线](docs/学习路线.md)：44维观测、SAC、奖励、原生模型与数据链路。
3. [答辩素材使用说明](docs/答辩素材使用说明.md)：每张图能说明什么、不能说明什么。
4. [原始数据汇总](artifacts/defense_pilot_v1/tables/summary.csv)与[数据检查](artifacts/defense_pilot_v1/data_checks.json)。

## 操作

```bash
./start_sim.sh                 # 二维主手面板，默认规则权重
./scripts/start_sac_demo.sh    # 明确加载本轮 seed0 的 SAC 权重
```

面板勾选跟随使能后，X控制左右、Y控制前后，右侧竖直Z滑块控制上下；停止按钮或Esc关闭跟随。默认三维视角中+X向右、+Y向前（远离观察者）、+Z向上。主端模型显示已与该任务坐标对齐；转动镜头只改变屏幕观感，不改变世界轴。SAC不会在无模型时假装回退成规则。改变场景使用 `scenario:=none|single|multi`，改变方法使用 `method:=manual|fixed|rule|sac`。旧三维拖动使用 `master:=interactive`，可重复输入使用 `master:=scripted`，记录重放使用 `master:=replay input_file:=...`。ROS master端口11313，不接硬件。

## 学习目录

```text
src/touch_aubo_shared/   ROS仿真、离线AUBO模型后端、共用仲裁与C++策略推理
src/omni_description/   原主端模型与网格副本
python/settings.py      训练超参数
python/environment.py   场景、合成主手、奖励与指标
python/sac.py           注释后的SAC核心
python/train.py         训练、版本记录与导出
python/evaluate.py      配对场景与逐帧评估
python/make_report.py   图表、统计和报告生成
python/validate_artifacts.py  数据与部署一致性检查
configs/                固定实验协议
scripts/                SAC演示与完整复现入口
artifacts/defense_pilot_v1/  本轮原始日志、模型、CSV、PNG/PDF、GIF和来源快照
```

## 本轮已经完成的运行

3个种子各训练20,000步；420个配对测试回合，另120个独立固定权重验证回合。单障碍SAC成功率55%，规则/验证集选权固定基线50%；未见多障碍SAC平均16.7%，两基线5%。统计区间触及零，仍是开发性结果，不构成显著优越或已完成泛化的结论。

图像按真实数据生成，保留失败与固定种子的案例；模型图是URDF/STL离线渲染，不能称为实机照片或RViz截图。学习策略只调共享权重，自主速度场仍为规则模块。

## 构建与验证

需要原工作空间的Touch消息、伺服数学头文件、ROS Noetic/MoveIt和原AUBO模型资源；不需要真机SDK。构建与旧入口细节见 [操作与早期记录](docs/操作与早期记录.md)。Python通过run_python.sh只读复用本机已有PyTorch环境，可设置SHARED_PYTHON覆盖；迁移时参考configs/runtime_versions.json。

```bash
./build.sh
./run_python.sh python/test_system.py
./run_python.sh python/validate_artifacts.py artifacts/defense_pilot_v1
./run_python.sh python/make_report.py artifacts/defense_pilot_v1
```

默认原模型范围尚无夹爪/力传感器附件几何；纯运动学、不模拟接触。所有控制均有界，碰撞检查为离散候选拒绝，不能宣称形式化连续安全。主端合成输入不代表真实人的操作分布。

方向映射已与 `aubo_teleop_release` 同步：从端 XYZ = scale × 主端 ZXY（普通场景 1.5，多球长任务 2.5）（符号 `[1,1,1]`）。面板、交互箭头及主端模型安装方向同步校正。历史实验与已训练模型文件保留原样；旧主手原始消息回放需先将 x、z 取反，以保持原任务轨迹。重新开展实验应生成新数据，不能把旧结果视作本次映射的验证。

虚拟 Touch 底座已改为水平落地，放置在从臂旁边；模型安装与输入坐标分离，主手实际末端在世界中的移动方向和从手目标一致（尺度 1.5）。姿态仍采用固定姿态的位置控制。

在线演示场景加入实验桌：所有障碍球底部贴合桌面，桌板和桌腿参与碰撞检查。默认桌面比从臂初始末端低 5.5 cm；可通过 `/shared_servo/table_height` 设置世界坐标高度。球的自定义 z 值会被贴桌高度覆盖。此改动尚未同步到离线训练场景，历史 SAC 仅用于演示，不能作为桌面场景验证结果。

固定起终点与球间距说明见 [在线实验操作](docs/在线实验操作.md)。所有方法共用起点和终点；GOAL 只是任务标记，仍由主手操作。

当前多球任务：三球大致共线，START → 球1/2间 WAYPOINT 1 → 球2/3间 WAYPOINT 2 → 末端 GOAL；桌子长边旋转为沿 Y，缩窄并降低以增加机械臂空间。具体操作和当前判据见在线实验操作说明。
