# 安装与配置

## 外部依赖

- Ubuntu 20.04 / ROS Noetic、catkin、Python 3、C++14 编译器。
- MoveIt、RViz、robot_state_publisher、joint_state_publisher、xacro。
- AUBO-i5 模型资源：需要 ROS 能找到 `aubo_gazebo`、`aubo_description` 和旧分段入口使用的 `aubo_i5_moveit_config`。
- OpenHaptics：`HD/hd.h` 与 `libHD`，Touch 厂商驱动及 USB 访问配置由原安装提供。
- 真机模式额外需要原 AUBO SDK：目录下包含 `include/aubo_driver/serviceinterface.h` 和 `lib/lib64/aubocontroller/libauborobotcontroller.so` 及其 SONAME 依赖。

SDK 和模型资源由用户已有开发包提供，仓库不重新分发厂商二进制或网格。

## 本机配置

将 `config/local.env.example` 复制为 `config/local.env`，填写当前机器实际路径。该文件被 Git 忽略，shell 脚本会加载它；无需修改包源码。若模型已在 ROS 搜索路径中，可不设置 AUBO_MODEL_ROOT。ROS_SETUP 默认 `/opt/ros/noetic/setup.bash`。

不使用配置文件时，也可直接设置环境变量：

```bash
export AUBO_MODEL_ROOT=/path/to/aubo_robot
export AUBO_SDK_ROOT=/path/to/aubo_driver
./scripts/build.sh --real
```

路径示例中的 `/path/to/...` 必须替换。模型根目录应包含对应 ROS 包；SDK 根目录应为 aubo_driver 包目录。根目录可通过 `rospack find aubo_gazebo` 与文件存在性检查确认。

## 构建选项

| 脚本参数 | Touch 采集 | SDK 真机节点 |
| --- | --- | --- |
| 无 | 构建 | 不构建 |
| --real | 构建 | 构建 |
| --mock-only | 不构建 | 不构建 |
| --real --mock-only | 不构建 | 构建，供无主手的只读/开发检查 |

最后一次构建的选项保存在 CMake cache 中；脚本每次显式设置两个选项。无 SDK 构建不会生成真机可执行文件。原始 catkin 选项分别为 `BUILD_TOUCH_DEVICE`、`BUILD_AUBO_REAL`、`AUBO_SDK_ROOT`。

在同一个目录构建和使用 `devel/` 运行，不复制已有 build/devel 到其他路径。迁移机器或目录时从源码重新构建。当前启动脚本面向 catkin devel 工作空间。
