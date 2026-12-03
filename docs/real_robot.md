# 真机从臂

## 入口与配置

```bash
./scripts/build.sh --real
./scripts/check_connection.sh
./scripts/real_monitor.sh
./scripts/real_follow.sh
# 退出只读/预览入口后，显式启用运动：
./scripts/real_follow.sh motion_enabled:=true
```

默认 `192.168.10.2:8899`，可在本机配置设置 ROBOT_IP，或传入 `robot_ip:=...`。ROS master 使用本机 11312。网络检查不修改网卡；启动前会拒绝明显的 VPN/TUN/回环误路由。路由正确且 TCP 可连不等于 SDK 登录成功。10003 是连接失败；曾观察到 10007 伴随登录响应超时，应核对正确有线链路与控制柜服务。

保持真实反馈与示教器一致，示教器正常上电并停止后再启动跟随。不同时运行其他机械臂控制客户端。程序不回零、不自动上电、不清报警、不修改已有工具负载和 TCP。

## 连续模式

默认 `control_mode:=continuous`，`motion_enabled:=false`。显式使能运动后，仍必须先松开 Touch 按键，再按住按键 1；只在有效会话开始时申请 TCP–CAN，不强制抢占其他程序控制权。松键先请求停止，再退出本节点拥有的模式。通信、缓冲、跟踪或停止异常会阻止继续发送。

目标比例 1.0、半径 10 cm，关节速度 0.08 rad/s、加速度 0.15 rad/s²，目标滤波时间常数 0.06 s。沿用原驱动的 5 ms 关节点语义，100 Hz 主循环短批次补充，目标缓冲 8 点，上限 12 点。SDK 调用不是硬实时；软件停止延迟未定量测量，不能替代示教器急停。

用户已确认原工作空间连续模式跟随效果良好。本次主要整理目录、配置路径、构建和文档；当前仓库重构后的硬件入口仍需在本机重新验收。

回退已验证旧分段模式：

```bash
./scripts/real_follow.sh control_mode:=segmented motion_enabled:=true
```

分段模式仍为比例 0.5、半径 5 cm、每段最多 3 mm，存在起停现象。

## 诊断与模型边界

`./scripts/diagnostics.sh real` 仅读取现有节点诊断，不另行登录 SDK。DI0/8 为原驱动急停双通道、DI1/9 为防护停止双通道，四项必须有效且都为 1；输入缺失或读取失败不沿用旧值。remoteHalt 仅作为观察量，不对未知极性另作许可推断；原有其他故障检查保留。

控制点为 wrist3_Link，末端姿态保持会话开始值。夹爪和六维力传感器功能暂不接入，模型也没有附件及外部环境几何，不能据此宣称接触控制或自动避障能力。

旧 SDK 读取 `./config`。launch 使用 `cwd=node`，构建时把 tracelog.properties 与 auborobot.conf 放到可执行目录的 config 子目录，并创建 logfiles。SDK 文件是本地初始化配置，不会自动重置控制柜工具参数。

原设备记录：Teachpendant V4.5.57-a57_b14a446；示教器显示 SDK V2.5.3_fbabcec；Server V4.5.111.fa4ba45-Alpha。示教器显示的 SDK 版本不代表本机链接库版本。

## 方向校正

从臂XYZ仍对应主手ZXY，连续与分段模式统一通过 mapping_signs: [1,1,1] 配置方向。相对旧版本 [-1,-1,1]，左右、前后反转，上下保持不变；速度、比例与限幅不变。先在默认预览确认方向，再启用真机跟随。改变设备安装朝向时可逐轴设置正负号。
