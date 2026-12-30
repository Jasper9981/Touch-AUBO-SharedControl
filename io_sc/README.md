# IO-SC 共享控制研究代码

在三目标平面避障任务中，时序意图网络从操作历史估计各目标概率，Actor 根据人工输入与机器人候选动作生成共享动作。训练时两个 Critic 分别估计环境回报与人机一致性回报。目标标签只用于生成模拟输入、训练监督和评估，推理接口不接收指定目标编号。

## 运行

在本目录执行。使用 Python 3.8、PyTorch 2.2.2 CPU、NumPy 1.24.4 和 SciPy 1.10.1。生成示范轨迹还需要支持 C++17 的 g++ 和 Eigen 3 头文件（Linux 下为 /usr/include/eigen3）。离线运行不依赖 ROS、Gazebo 或机器人。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
./run.sh smoke
```

| 命令 | 工作内容 |
|---|---|
| `./run.sh smoke` | 无需模型的离合、运动学、人工直控及网络结构自检 |
| `./run.sh prepare` | 生成规划示范、行为克隆子策略和基线预训练参数 |
| `./run.sh test` | 准备权重并运行离线单元测试，缺历史训练日志时跳过日志配对测试 |
| `./run.sh baselines` | 训练对照组，评估新布局、分阶段控制权及独立目标分配 |
| `./run.sh ablation` | 四组消融、分项回报预测、换种子复核与交叉评估 |
| `WORKERS=4 ./run.sh all` | 依次执行两条实验流程，默认使用两个工作进程 |

训练耗时较长。生成的数据和权重留在本地。脚本会复用已有检查点，变更训练设置或独立复跑时请使用干净目录。评估结果写入 `oh_recheck/results/` 与 `component_study/stats/`。

## 主要实现

- `expert_rrt.cpp`、`expert.py` 生成并验证轨迹。此处为 Oh 等（IROS 2021）方法的平面重实现。
- `v4/task.py` 定义四类模拟操作者、碰撞判定、意图先验和奖励。`v4/policy.py` 学习候选动作。
- `v4/agent.py` 实现意图历史、动作仲裁、分项价值估计和相消纠偏。`v4/base/strict/learn.py` 实现 Oh-DDPG 基线。
- `oh_recheck/common.py` 定义实验配置。`scaled` 使用统一候选动作生成方式并关闭附加切向引导。`v4` 保留早期引导，供对照使用。
- `interface/anchor.py` 接收同一次接合内相对锚点的二维笔柄偏移量（毫米），重接时以从端当前反馈位置（米）新建 Anchor。每 100 ms 生成归一化人工动作。平面增益 4.5 仅用于仿真。
- `interface/controllers.py` 提供 DC、LB、Oh-DDPG 和 IO-SC 推理，沿用原交互版本的 `v4/runs` 权重和候选动作。无控制台、设备驱动或真机启动程序。`devices.py` 与 `assets/` 只保留离线运动学模型及来源说明。

## 消融设置

| 方法标识 | 价值估计 | 意图更新 |
|---|---|---|
| `compact` | 单路 | 仅目标监督 |
| `cancel1` | 单路 | 联合更新 |
| `cancelS` | 双路 | 仅目标监督 |
| `cancel` | 双路 | 联合更新 |

仅目标监督组在动作合成前阻断意图概率的梯度。四组均保留相消纠偏。每组采用相同的 12 个种子和每种子 200 回合训练。另取 12 个种子复核双路条件下的联合更新。分项预测检验在同一模型和轨迹上比较保留两路输出与只保留求和结果。发布版对本次生成的训练序列作配对核验，无需历史模型和实验记录。
