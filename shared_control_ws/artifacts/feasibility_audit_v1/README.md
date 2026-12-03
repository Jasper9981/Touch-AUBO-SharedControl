# 毕业路线前置可行性审查

对应决策说明：../../docs/毕业论文研究方案与可行性审查.md。

- summary.json、cases.json：既有40个障碍场景的目标状态、5种常比例、特权短时搜索及快速构造路径。
- strict_summary.json、strict_paths.json：较低速参考路径，20 ms采样姿态误差≤0.02 rad；同时记录时间、会话半径、每100 ms主端IK/FK映射检查。主端检查是第一条已找到路径的兼容性检查，不是完整共同工作空间搜索。
- audit_cases.csv：逐场景汇总，保留失败和目标接触对。
- feasibility_example.png/pdf：场景1000000的构造路径与旧策略尝试。控制输入和速度不同，仅说明可行性诊断，不是算法公平对比。

无碰撞或路径可行仅针对现有模型几何及离散采样。原模型缺少pedestal碰撞几何和末端附件；不能当作物理安全证明。没找到路径不证明无解；近邻分支目标碰撞不证明全部IK分支碰撞。特权短时搜索不是可部署策略，也不是数学最优上界。

审查工具是独立shared_feasibility后端，不替换已验证控制器；已核对积分一致和快照恢复。原defense_pilot_v1中532个交付文件的哈希检查未变化，原型测试8项通过。

复现：先在已配置的ROS工作空间构建shared_feasibility，然后通过run_python.sh运行python/audit_feasibility.py和python/audit_strict_paths.py。不要把这批已经分析过的场景称为下一轮未见测试集。
