# AUBO 真机独立接入

机器人 IP：`192.168.10.2`，当前按本地 SDK 默认端口 `8899` 配置。

已从示教器确认的版本：Teachpendant `V4.5.57-a57_b14a446`（2025-06-12 构建），示教器显示的 SDK `V2.5.3_fbabcec`，Server `V4.5.111.fa4ba45-Alpha`。示教器显示的 SDK 版本不能代替本机实际链接库的版本确认。

此前自定义就绪检查将 `remoteHalt=1` 单独视为禁止运动，造成 `ready=0`。对照原 `/home/lu/catkin_ws/src/aubo_robot/aubo_driver/src/aubo_driver.cpp` 后，现已改用该驱动的双通道安全输入依据：控制器 DI 0/8 判断急停，DI 1/9 判断防护停止，任一通道为 0 均阻止运动；四个输入必须全部成功读取为有效二值。`remoteHalt` 继续输出原始诊断值，未对其未知极性作新的推断。其他现有报警检查继续生效；用户已确认修正后的真机跟随成功。

提供两个独立入口：`start_monitor.sh` 仅查询真机状态；`start_follow.sh` 接收真实 Touch 输入，默认只预览映射目标，显式设置 `motion_enabled:=true` 后才允许运动。默认使用新增连续模式，旧分段模式保留为回退；旧模式与新连续模式均已由用户确认真机跟随成功，连续模式效果良好；软件停止延迟尚未定量测量。

夹爪动作和六维力数据暂不接入。由于硬件仍安装在末端，程序保留控制柜已有的工具负载与 TCP 设置，不调用空载初始化、自动上电或工具参数重置接口。

## 只读连接

如出现 `SDK login failed code=10003`，含义是 TCP socket 连接失败，尚未进入关节读取或逆解。先在本机普通终端运行：

```bash
/home/lu/aubo_real_ws/check_connection.sh
```

脚本只显示本机地址、到 `192.168.10.2` 的路由和端口 `8899` 的 TCP 连接结果，不登录 SDK、不发送机器人控制数据，也不修改网卡。路由若经过 VPN/TUN，应核对机器人网段路由；连接超时或被拒绝时，应检查链路、地址与控制柜 SDK 服务。TCP 可连接后仍需独立验证 SDK 登录。

`CommunicationType_Login` 超时并返回 `10007` 表示本次 SDK 登录请求没有收到回应，不能仅凭 TCP 可连接判断 SDK 正常。两个启动脚本会先做只读路由检查，TUN/TAP/WireGuard 或回环路径会阻止启动，不修改网络。确认仍走正确有线链路后若登录仍超时，应退出其他控制客户端并核对控制柜 SDK 服务状态，不应反复启动多个客户端或直接尝试运动。

在本机终端执行：

```bash
/home/lu/aubo_real_ws/start_monitor.sh
```

默认显示以 AUBO-i5 模型重建的真机关节位置；启动前不预设 home 位姿。可追加 `rviz:=false` 仅读取状态。应在示教器上核对真实机型和六关节读数，再将显示结果用于后续控制开发。

观察话题时使用真机专用端口：

```bash
source /home/lu/aubo_real_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11312
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
rostopic echo /aubo_real/status
rostopic echo /aubo_real/joint_states
```

电脑需能够访问机器人网段，电脑与机器人的地址不能相同。现有 ROS 开发包的 README 标注适配 V4，真机版本已记录于本文开头。设备信息中的 revision 字段不等于示教器软件版本。

## 与仿真隔离

- 真机接入代码位于 `/home/lu/aubo_real_ws`，独立编译，不修改 `/home/lu/master_slave_ws` 或原 AUBO 开发包。
- 真机只读启动脚本使用 ROS master `11312`；原仿真仍使用 `11311`。
- 只读节点不打开 Touch，可以与主手仿真同时运行；真机跟随会打开 Touch，因此运行跟随前应先退出仿真采集，避免两个进程争用同一设备。仿真代码与配置不变，之后仍可正常重启。
- 原仿真继续执行 `/home/lu/master_slave_ws/start_sim.sh`，不需要更改参数。

## 真机主从预览与低速跟随

如果主手输入已使能却显示 `ROBOT_NOT_READY_WAIT_RELEASE`，查看终端的 `ROBOT_NOT_READY_REASON`，或在节点运行时执行 `/home/lu/aubo_real_ws/show_diagnostics.sh`。该命令仅订阅诊断话题，不另行登录 SDK。`safety_io_code=0 safety_io_valid=1` 表示成功取得四个安全输入，`DI0=DI8=DI1=DI9=1` 才允许继续；`-1` 表示尚未取得值。`armPowerStatus` 应为 1，急停、碰撞、通信/关节/编码器报警、过流、奇异过速与 `forceControlMode` 应为 0；状态枚举 0 表示停止，1 表示运行。`remoteHalt` 作为观察值显示，不单独参与当前就绪许可。

### 原主从代码对照

- `/home/lu/torchtm`：Touch 设备驱动、OpenHaptics 库及示例。
- `/home/lu/touch-aubo/src/touchtm_pub/src/touchtm_pose_publisher.cpp`：发布 `/touchtm_end_pose`，50 Hz，位置从毫米转换为米，同时发布姿态。
- `/home/lu/catkin_ws/src/aubo_robot/aubo_demo/src/slave_touchtm_node.cpp` 与 `/home/lu/teleop-backup-20261110/slave_touchtm_node.cpp`：订阅主手位姿，使用 MoveIt 规划与执行。原映射采用约 5.879 倍位移、X←Z/Y←X/Z←Y 的轴置换、Z 方向 0.5 m 偏移及姿态修正。
- 原 AUBO 驱动：进入 TCP–CAN 透传，发送关节轨迹并根据控制器安全 DI 判断急停/防护停止，没有将 `remoteHalt` 当作独立运动许可。

连续模式仅参考原驱动的 TCP–CAN 接口、200 Hz 采样周期及缓冲计数语义；控制算法使用已验证仿真的阻尼雅可比速度解算、目标滤波与连续积分，不恢复旧 MoveIt 整段执行与绝对位姿映射。原主从工程与仿真工作空间均未修改。

旧工程仅作为设备、SDK、ROS 接口、规划组、坐标系和安全输入地址/电平配置的参考，不作为控制算法效果的基线。已撤回从旧节点额外引入的 IK 一致性约束。新入口保持实际关节状态初始化、相对位置映射、按键使能和已有的求解后路径检查；不继承旧绝对位姿映射、5.879 倍放大或完整轨迹反复起停的实现。控制算法的改进以已验证的连续仿真体验和后续真机实测为依据。

此前开发包已成功控制过该真机，可作为 SDK 兼容性的已有依据。此入口仍需先确认真机关节读数和显示方向一致，不与其他 AUBO 运动驱动同时运行。机器人由示教器正常上电并处于停止状态；程序不自动上电、不解除急停、不恢复碰撞报警、默认预览不进入 TCP–CAN；连续运动模式只在有效按键会话开始时申请透传控制权，不强制退出其他程序的模式。若其他程序占用了透传控制，应先由原程序退出该模式。

先退出仿真和只读入口，运行目标预览：

```bash
/home/lu/aubo_real_ws/start_follow.sh
```

先松开按键，再按住按键 1 移动主手。`/aubo_real/target` 和 RViz 的坐标轴显示目标，机器人不会运动。状态应出现 `PREVIEW_ONLY_NO_MOTION`。连续模式的预览只验证映射和反馈，不执行运动路径验证。

预览方向与读数确认后，Ctrl+C 退出，启用低速真机运动：

```bash
/home/lu/aubo_real_ws/start_follow.sh motion_enabled:=true
```

仍需先松键，再按住按键 1 小幅移动，并先验证松键停止。连续模式位移比例为 1.0、会话半径 10 cm，均为旧值两倍；关节速度仍为 0.08 rad/s、加速度仍为 0.15 rad/s²。位置目标经过 0.06 秒时间常数滤波，关节点以 5 ms 间隔积分，保留跨批次速度，避免每个小目标重复起停。主循环 100 Hz，通过短批次补充控制器缓冲，目标 8 点（约 40 ms），超过 12 点禁止发送。普通 ROS/SDK 调用不是硬实时，实际周期需验证。

每个发送点检查关节限位与模型自碰撞，发送前复查按键、会话、输入时效及机器人状态。出现 `STREAM_UNDERRUN_WAIT_RELEASE`、`STREAM_CYCLE_LATE_WAIT_RELEASE`、`BUFFER_LIMIT_WAIT_RELEASE` 或 `TRACKING_ERROR_WAIT_RELEASE` 时停止当前会话，排查通信与执行周期后再试，勿通过盲目扩大缓冲掩盖问题。松键先请求 SDK 停止，再退出本节点取得的透传模式；停止或退出失败会锁定进程并提示使用示教器。

如新模式不适配当前控制器，退出后可恢复已成功运行的旧分段模式：

```bash
/home/lu/aubo_real_ws/start_follow.sh control_mode:=segmented motion_enabled:=true
```

旧模式保持 0.5 倍映射、5 cm 半径、每段最多 3 mm，仍可能分段起停。两种模式不能同时运行。

控制点为模型的 `wrist3_Link`（法兰侧参考点），姿态参考在每次按键时记录；不会根据尚未知晓的工具尺寸虚构夹爪 TCP。当前模型尚未包含夹爪和力传感器的碰撞几何，也未建立外部环境模型，因此只适用于末端周围无接触、留有余量的初始运动验证，不能用于自动避障或接触任务。

松键、主手输入超过 0.2 秒未更新、反馈读取失败或机器人诊断异常时，会阻止新目标并对本节点已发出的运动请求 SDK 停止。SDK 通信调用仍可能阻塞；软件停止的实际延迟需要测量，不能替代示教器的急停。停止请求失败会显示 `STOP_FAILED_USE_PENDANT`。通信、运动或停止失败会锁定该进程，排查后重新启动。

## 验证与限制

### SDK 相对路径配置

旧 SDK 在登录初始化时读取当前进程目录中的 `./config/tracelog.properties` 等文件。真机 launch 已设置 `cwd="node"`，构建时会把独立配置复制到 `devel/lib/aubo_real_monitor/config`，并创建同级 `logfiles`。其中 `auborobot.conf` 复制自原 AUBO 开发包，作为 SDK 本地配置，不调用机器人参数写入接口；原开发包与仿真配置均不修改。

如果出现 `could not open file ./config/tracelog.properties`，应检查运行目录和上述配置，不能据此判断机械臂姿态或逆解有问题。SDK 日志位于 `devel/lib/aubo_real_monitor/logfiles/aubo_sdk.log`。只检查文件可读及 SDK 对象初始化、不登录机器人的命令：

```bash
cd /home/lu/aubo_real_ws/devel/lib/aubo_real_monitor
./sdk_config_check
```

此检查不验证网络连接、登录流程或真实运动。若后续出现 `AUBO_REAL_STARTUP_ERROR`，应根据该行的 SDK 登录或反馈错误继续排查。

连续模式配置为 `src/aubo_real_monitor/config/real_servo.yaml`，旧分段配置为 `real_follow.yaml`；两种模式均限制真机关节速度与加速度。分发前复查按键、会话版本和数据时效，避免松键后执行旧规划。

```bash
source /home/lu/master_slave_ws/devel/setup.bash
cd /home/lu/aubo_real_ws
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j2
catkin_make test_command_gate test_streaming -j2
./devel/lib/aubo_real_monitor/test_command_gate
./test_continuous.sh
```

10 项离线测试覆盖默认预览禁止运动、松键/故障/旧会话阻止运动、时间戳有效性、高速仿真参数拒绝，以及原驱动双通道输入的正常、急停、防护停、缺失、非法、冲突和读取失败场景。构建通过和离线测试不等于真机联调完成。Codex 执行环境限制网络套接字，真实通信、SDK 停止效果、工具配置一致性和模型误差均需在本机终端验证。

新增 5 项连续模式离线测试覆盖缓冲上限、控制权归属与停止顺序、共用就绪判断、跨批次速度/加速度连续性，以及实际 AUBO 模型中的收敛、姿态与自碰撞检查。当前共 15 项测试通过；不包含 SDK 真机执行测试。
