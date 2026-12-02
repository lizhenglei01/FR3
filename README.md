# Flexiv 双臂基本操作与 RViz 轨迹预览

项目按公共配置、基础操作和 ROS 动作模块拆分：

| 模块 | 用途 | 运行环境 |
| --- | --- | --- |
| `actions/basic_control/` | 读取机械臂/Grav 状态；单臂或双臂归位到共享 Home，并完全打开夹爪 | Conda `piano`、项目内的官方 Flexiv RDK v0.9 |
| `actions/ros_control/piano_motion/actions/system_control/` | 启动实体双臂、ROS 控制器、MoveIt 和 RViz | ROS Noetic、原 Flexiv ROS 驱动 |
| `actions/ros_control/piano_motion/actions/vertical_pose/` | 搜索夹爪竖直向下姿态，规划“向下 → 返回 Home”，在 RViz 中逐段预览或执行 | Python 3、ROS Noetic、MoveIt |

共享配置位于 `common/`，所有功能集中在 `actions/`。`ros_ws/src/piano_motion` 是指向 ROS 集成模块的符号链接；顶层 `backhome.py`、`home_positions.json` 和 ROS 包顶层 `launch/` 是兼容入口，现有命令仍可使用。目录职责及新增功能规则见 `actions/README.md`。

`basic_control` 不导入旧工作区中的 Python 包。RViz 程序是本项目的 Python ROS 节点，通过 `moveit_commander` 和 MoveIt 的 FK/IK 服务完成计算；现有 ROS 工作区只提供双臂 URDF、控制器、规划配置和 RViz 界面。两个程序不要同时连接真实控制柜。

```text
flexiv_arm/
├── common/                         # 跨功能共享配置
├── actions/
│   ├── basic_control/              # RDK 状态、故障、夹爪、Home
│   └── ros_control/piano_motion/
│       └── actions/
│           ├── system_control/     # 实体 ROS 基础设施
│           └── vertical_pose/      # 竖直姿态动作
├── ros_ws/src/piano_motion -> ...  # Catkin 集成入口
├── backhome.py -> actions/...      # 兼容入口
└── home_positions.json -> common/... # 兼容入口
```

## 1. 状态与归位：`backhome.py`

项目自带 [Flexiv 官方 RDK v0.9](https://github.com/flexivrobotics/flexiv_rdk/commit/00cd9c702d4797b8079c5d22de5b3c6e0fca5cba) 的 Python 3.8/Linux x86_64 库，位于 `vendor/flexiv_rdk/`。本机已在 `piano` 环境中安装。重新创建环境时，从项目根目录运行：

```bash
cd /home/robotpc/lsw
conda env create --file environment.yml
conda activate piano
python -m pip install --no-index --no-build-isolation --no-deps ./flexiv_arm/vendor/flexiv_rdk
```

正常使用：

```bash
conda activate piano
cd /home/robotpc/lsw/flexiv_arm
python backhome.py both status
python backhome.py both gripper-status
python backhome.py both clear-fault
python backhome.py left status
python backhome.py right status
```

`left`、`right` 可以单独指定，`both` 处理两侧。左臂 IP 为 `192.168.2.101`，右臂 `192.168.2.102`，本机有线网口默认 `192.168.2.200`；地址变动时可追加 `--local-ip 地址`。`status` 和 `gripper-status` 只读；`clear-fault` 只在急停已释放时清除故障，不使能机械臂且不发送运动命令。

执行 `home` 或 `gripper-open` 时若检测到 fault，程序会在交互终端提示一次：输入 `r` 清除相关机械臂故障并继续原动作，输入 `a` 中止且不发送运动命令。非交互运行不会自动清除故障，会直接中止并提示先执行 `clear-fault`。

确认现场运动区域、急停及两臂状态后，可执行：

```bash
python backhome.py left gripper-open
python backhome.py right home
python backhome.py both home
```

`gripper-open` 只打开夹爪，不执行关节运动。`home` 先核对设备序列号、关节限位、故障和急停，再读 Grav 的最大开口；两臂执行时，两个线程都通过预检后并发下发各自的 `MoveJ`，不提供硬件时钟同步。随后核对 `reachedTarget` 与每个关节角误差不超过 `0.005 rad`，最后将夹爪打开到 RDK 报告的 `maxWidth` 并检查反馈。任一臂失败会通知另一臂停止后续步骤。程序不会自动清除故障；**不做两臂之间或与现场障碍物的碰撞规划**。目前已验证双连接及并发调度，尚未实机执行 `both home`。

`common/home_positions.json` 记录于 2026-10-05 15:42，定义了本项目的 home 关节姿态；夹爪全开是 home 的另一部分，与 RDK 内置 `Home()` 不同。机械臂未就绪时 `maxWidth=0` 不能单独说明夹爪故障。2026-10-05 16:09 的只读检查中，两臂上电后 Grav 均报告最大开口 `0.100 m`。如果在已就绪状态下仍返回 0，可按 [Grav 官方手册](https://flexiv.com/uploaded/en/resource/file/2024/04/03/qwen7jq0vz8.pdf)检查 Elements 2.x 的 `Settings → Tool → GripperFlexiv → APPLY`（随后重启），或 Elements 3.x 的 `Settings → Device` 夹爪启用状态。

## 2. RViz 候选姿态与逐步预览

在原 `/home/robotpc/wy/robot_arms/flexiv_ros_ws` 中找到了 `dual_arm_robot/launch/moveit_control.launch`、`moveit.rviz`、`RvizVisualToolsGui` 和 `dual_rizon_arm` 规划组。双臂规划组要求启动参数 `dual_mode:=unified`；原工作区的默认值是 `separate`。系统已安装 ROS Noetic、RViz 与 MoveIt。

先编译本项目的 ROS 节点：

```bash
conda deactivate  # 如果当前终端已激活 piano
source /opt/ros/noetic/setup.bash
cd /home/robotpc/lsw/flexiv_arm/ros_ws
catkin_make -j2
```

每个 ROS 终端都加载两个工作区。推荐直接加载项目脚本：

```bash
conda deactivate  # 如果当前终端已激活 piano
source /home/robotpc/lsw/flexiv_arm/setup_ros.sh
```

其中项目工作区必须用 `setup.bash --extend` 加载。省略 `--extend` 会从 `CMAKE_PREFIX_PATH` 中移除原 Flexiv 工作区，随后出现 `Cannot locate node of type [flexiv_hardware_interface_node]`，并导致 `/joint_states`、当前位姿和控制器全部不可用。

终端 A 启动 **fake controller** 和 RViz，不连接控制柜：

```bash
roslaunch piano_motion preview_fake.launch
```

终端 B 启动候选姿态预览，默认 `execute:=false`，不会发出真实运动命令：

```bash
roslaunch piano_motion vertical_preview.launch
```

在 RViz 的 `RvizVisualToolsGui` 面板点击 **Next**：第一次确认向下轨迹并切换到返回 home 的轨迹，第二次结束预览。蓝色轨迹代表左臂，绿色代表右臂。程序从保存的 home 关节角计算法兰位置，保持夹爪 `+Z` 轴朝世界坐标 `-Z`，搜索小范围可达候选，再由 MoveIt 对双臂轨迹做规划；返回 home 的轨迹从预测的向下终点起算。若 IK 或规划失败，程序报错且不会执行运动。

无图形界面的只规划检查可在终端 A 加 `use_rviz:=false`，终端 B 加 `step:=false`。在 fake controller 下已验证两段各 26 个轨迹点的规划；候选姿态两侧 TCP 高度约为 `-0.138 m`、`-0.134 m`，夹爪轴均竖直向下。以上数值来自当前 ROS 模型，不是实机轨迹测试。

若将来用真实机械臂逐段执行，需要先停止 `backhome.py` 进程，确保机械臂确实在记录的 home、夹爪全开，确认 RViz 中的双臂模型与现场安装、障碍物一致。每个终端先运行 `source /home/robotpc/lsw/flexiv_arm/setup_ros.sh`。

终端 A 启动实体双臂硬件、统一 MoveIt 规划组和 RViz：

```bash
roslaunch piano_motion real_control.launch
```

这个启动文件不加载原 `dual_arm_robot/moveit_control.launch` 中与双臂控制无关的 `easy_handeye` Python 2 脚本。看到左右硬件节点均显示连接成功、控制器已启动，而且 RViz 显示的关节姿态与实机一致后，才在终端 B 运行：

```bash
roslaunch piano_motion vertical_preview.launch execute:=true
```

执行模式在每段运动前等待 RViz 的 **Next**；本项目未对真实轨迹进行实机测试。原工作区的桌面碰撞体在 `world.xacro` 中被注释，**当前 fake 预览只验证模型内已有的碰撞几何，不代表现场路径安全**。

本机 Flexiv ROS 硬件节点已增加正常退出处理：终端 A 收到 `Ctrl+C` 后会先调用 RDK `stop()`，待机械臂进入 Idle 再断开网络。若进程被强制结束、电脑断电或网络中断，控制柜仍可能报告 `RDK Timeliness Monitor` fault。待所有 ROS 控制进程退出后可显式清除；不要在终端 A 仍连接控制柜时运行：

```bash
conda activate piano
cd /home/robotpc/lsw/flexiv_arm
python backhome.py both clear-fault
```
