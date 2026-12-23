# 模型观测接入

项目根目录 `client.py` 通过 Flexiv RDK v0.9 获取单臂 TCP 和 Grav 夹爪反馈，按现有 TCP JSON 行协议发给 SIRIUS。

```bash
cd /home/robotpc/sirius
python3 client.py --server-ip 10.100.100.6 --port 8765 --arm left --count 10 --print-observation
```

运行环境为 Python 3.8。优先使用环境中安装的 `flexivrdk`，也可直接加载仓库自带的官方二进制。`piano` 环境同样可用。默认左臂 `192.168.2.101`，右臂通过 `--arm right` 选择。本机机械臂接口默认 `192.168.2.200`，可通过 `--local-ip` 覆盖。`--robot-ip` 可覆盖控制柜 IP。

| 客户端字段 | 驱动来源及转换 |
| --- | --- |
| `robot0_eef_pos` | `RobotStates.tcpPose[0:3]`，米，所选机械臂基座坐标系 |
| `robot0_eef_quat` | `tcpPose` 中的 `wxyz` 转为 `xyzw` 并归一化 |
| `robot0_gripper_qpos` | Grav 总开口 `width` 映射为 `[width/2, -width/2]`，米 |
| `object` | 默认沿用原客户端的 14 维模拟值，启动时打印数据来源 |

基座坐标直接作为当前观测坐标。与训练仿真世界坐标的标定、TCP 工具定义以及仿真夹爪的零位需要现场核对。双指位置按对称夹爪映射。实机回传的是 Grav 总开口。

2026-11-25 左臂反馈核对中，TCP 相对法兰沿局部 Z 轴偏移约 0.15 米，姿态与法兰一致。这与现有 ROS 模型 `grav.xacro` 的 `tcp` 定义吻合，该模型将它定义为开指参考 TCP，固定偏移为 `[0, 0, 0.15]`。`closed_fingers_tcp` 定义为 `[0, 0, 0.20]`，两者对应不同参考点。当前观测使用控制柜活动 TCP，启动日志会输出实测偏移。物理指尖中心与参考 TCP 的关系仍需按实际手指配置核对。

实机观测请求附带顶层 `gripper_state`，包含 `state`、`feedback_valid`、`width_m`、`max_width_m` 和 `is_moving`。开合状态为 `open`（全开）、`closed`（闭合）、`partial`（中间开口）、`moving`（运动中）或 `unknown`（反馈未就绪）。开闭端点判断容差为 0.002 米。`maxWidth=0` 时状态为 `unknown` 且 `feedback_valid=false`。原模型的 `obs.robot0_gripper_qpos` 仍传递原始开口的映射值。服务端需自行使用顶层状态，客户端收到动作回复只能确认请求被服务端接受。

`object` 属于物体观测，需要由视觉或其他传感器提供。提供 `--object-file /path/to/object.json` 后，客户端每帧重新读取文件中的 14 个数值，字段顺序及参考坐标应与模型训练数据一致。文件内容为 JSON 数组，更新程序应通过写临时文件后重命名来完整替换它。

```bash
python3 client.py --server-ip 10.100.100.6 --arm left --object-file /path/to/object.json --count 0
```

`--source mock` 可运行原来的全模拟通信检查。`--count 0` 持续发送，Ctrl+C 退出。`机械臂通讯/client.py` 使用同一份客户端实现。

客户端读取反馈、发送观测并打印模型动作。夹爪 `maxWidth=0` 时启动日志会说明开口反馈尚未确认，仍发送 RDK 返回的开口值。TCP 或夹爪数值无效时，程序会等待 `--state-timeout` 指定的秒数，超时后输出控制柜的急停与就绪状态。启动 RDK 客户端前需结束占用同一控制柜的其他 RDK/ROS 控制进程。

## 使用 MoveIt 执行左臂抓取

单终端脚本自动加载本仓库的 ROS 工作空间，复用已运行的左臂驱动和 MoveIt，或启动缺少的服务。默认增量为 `0 0 -0.2` 米。实机驱动启动时会连接并使能左臂，已有故障时可能尝试清除。脚本等待控制器、规划服务和实测七轴反馈就绪，退出时关闭本次自行启动的服务。

```bash
cd /home/robotpc/sirius
./run_left_pick.sh --plan-only
```

左臂现场任务的 `pick_home` 来自 2026-12-17 21:27 已完成抓取的回程末帧，记录了序列号、基座系与世界系 TCP 位姿、七轴角度和夹爪开口。使用该任务文件时，程序从实测状态规划回到保存的七轴角度（`go_to_pick_home`），再从该点规划抓取和回程。所有阶段预检通过后才下发运动。启动时已在 Pick Home 的容差内会跳过回位运动。开始抓取前连续三帧核对停稳、每个关节的偏差在 0.5° 以内、TCP 位置误差在 10 mm 以内、朝向误差在 3° 以内。OMPL 自由空间规划没有总时限，单轮超时会重试，按 Ctrl+C 可取消。不可行路径、无效状态或其他错误按原流程处理。实际执行使用同一入口。

```bash
./run_left_pick.sh --execute --gripper-offset-m 0 0 -0.2
```

单独校准回位用 `./run_left_pick.sh --home-only --plan-only` 预检，或用 `./run_left_pick.sh --home-only --execute` 执行。该模式只规划到已保存关节姿态的运动，并在终点核对实测 TCP。日常抓取会自动包含相同的回位检查。

通过 `--joint-speed-deg-s` 和 `--joint-accel-deg-s2` 设置七个关节的速度、加速度上限，单位分别为度/秒和度/秒²。例如以 4°/秒、8°/秒² 运行增量抓取。

```bash
./run_left_pick.sh --execute --gripper-offset-m 0 0.3 -0.2 \
  --joint-speed-deg-s 4 --joint-accel-deg-s2 8
```

两个参数同样适用于 `--plan-only`、`--home-only` 和直接调用 `pick_demo`。任务 JSON 可配置 `joint_speed_deg_s` 和 `joint_accel_deg_s2`，命令行数值优先，两处均省略时采用 2°/秒和 4°/秒²。数值必须为有限正数，规划、时间参数化、关节余量准备和反向回程共同使用本次配置，最终数值写入 JSONL。各阶段的 TCP 速度和 MoveIt 模型中的运动上限也会影响实际速度。

左臂任务的 `max_force_delta_n` 默认为 20 N。单次运行可用 `--max-force-delta-n 20` 指定上限，单位为牛顿。抓取程序计算当前外力向量与启动时外力向量之差的模长，超过该值就停止。本次采用的数值会打印在启动终端，并写入任务 JSONL。

相对抓取会先规划初始关节余量调整和指尖朝下。进入余量时，仅将距硬限位大于 1° 且余量不足或等于 10° 的关节向内移到 20° 余量，其他关节位置保持固定。1° 对应轨迹控制器的跟踪容差。接近时同时移动 TCP 并调整腕部朝向。实测夹持中心到达物体正上方 10 cm（位置容差 10 mm）、指尖朝下误差在 2° 以内且机械臂停稳后，程序在该处开爪。下降前再次核对位置和朝向。只输入高度增量时，规划程序可以尝试不同的向下腕部朝向。程序在第一条运动指令之前检查准备、抓取、回程和在起点松爪的全程。任一段无法通过则整次取消。

`--gripper-offset-m DX DY DH` 以 Pick Home 的 TCP 位置为原点，方向取对齐后的工具轴。仅保存 TCP 而未配置 `pick_home.q_rad` 的旧任务，使用启动时的实测 TCP 计算相对目标。DH 为负表示朝指尖。示例先到起点下方 10 cm，再到下方 20 cm，在目标处闭爪，垂直抬升 10 cm，保持夹紧回到 Pick Home。实测 TCP、已保存的七轴角度和停稳状态通过检查后，才执行 `release_at_home` 松爪。仅保存 TCP 的相对任务在回程优先保持指尖朝下；这条路径未通过时，程序会尝试边返回边恢复启动姿态。选定的回程姿态写入 JSONL 的 `planned_task`。

对记录了七轴 Pick Home 的任务，夹爪已对齐时，如果 MoveIt 的笛卡尔接近或下降路径未通过检查，程序会尝试使用当前 MoveIt 模型的雅可比矩阵和关节限位连续求解。闭爪后优先反向使用下降轨迹抬升，在保持姿态的回程中反向使用接近轨迹。反向轨迹需要从当前规划关节位置接续，并在闭爪模型下重新通过碰撞、关节余量、速度和 TCP 路径检查。保持姿态的回程要求插值采样点与 Pick Home 的姿态偏差不超过 2°。

直接调用 `/usr/bin/python3 -m actions.model_client.pick_demo pick_job.json` 时，也可指定 `--target-world-m X Y Z`，表示希望两指夹住的世界坐标点，使用任务文件的 `world_down_orientation_xyzw`。实验世界原点与左臂基座原点重合，基座在该世界系的 RPY 为 `[-1.8326, 0, 0]` rad。转换后给 MoveIt 的位姿以 `l_base_link` 为参考。TCP 到夹持点偏移取自 `tcp_to_grasp_point_m`，省略时为零。`tcp_bounds_frame` 选择 TCP 工作范围使用的坐标系。

### 轨迹检查和日志

七个关节的上下限取自指定控制柜。进入抓取区间后，规划和实测均要求距每端大于 10°。预检从实测关节角开始，同时核对控制器和 MoveIt 模型算出的 TCP 起点（10 mm、1°），并用实测法兰到活动 TCP 的变换换算目标。下降、抬升等直线段使用 MoveIt 的笛卡尔路径，必须完成 100%。保持姿态的转移优先尝试直线，自由空间规划使用 OMPL RRTConnect。检查相邻路点最大角差 5°、控制器样条的关节上下界，以及插值采样处的 TCP 范围和模型碰撞。碰撞检查覆盖规划场景内已建模的几何，现场新增障碍物需加入场景。

程序先检查全部阶段，再逐段发送同一份七轴轨迹。运动中检查关节、TCP、外力和力矩反馈。起点、接近、下降、夹爪开合时和回程的到位判定统一使用 10 mm 的三维位置误差上限。下降前核对夹持中心位于目标上方 10 cm，朝向误差在 2° 以内。JSONL 记录各阶段预检通过的七轴路点、时间、速度、加速度、指令、实测 TCP、夹爪开口和外力。中止原因记录为 `aborted`。闭爪反馈确认开口变化与停稳；抓住物体仍需实际确认。

### 固定 Pick Home 和离线预览

带有 `object_position_m`、`clearance_m` 等字段的固定 Pick Home 任务支持搬运和放置。配置 `place_point_m` 时在指定的放置点松爪，省略时夹持物体回到 Pick Home 后松爪。可参考 `pick_demo.example.json`。下面的离线预览使用文件中的起点，输出 TCP 目标序列。

```bash
/usr/bin/python3 -m actions.model_client.pick_demo actions/model_client/pick_demo.example.json
```

现场任务使用实测参数并移除 `example_only`。记录了七轴角度的任务在抓取前自动回到 Pick Home。仅记录 TCP 的传统固定起点任务要求从保存的位姿开始（10 mm、3°），夹爪停稳且张开。读取、保存 Pick Home 的 `--read-tcp left` 和 `--save-pick-home` 直接连接 RDK，请在 ROS 硬件驱动停止后使用。相对目标返回启动位置，回程朝向由整条预检确定。`--target-world-m` 返回启动时的 TCP 位姿。

### 重新构建本仓库的 ROS 包

在具有 ROS Noetic、MoveIt 和本项目硬件依赖的主机上运行。工作空间引用本仓库源码，生成新的 `flexiv_msgs/PickFeedback` 和硬件节点。

```bash
cd /home/robotpc/sirius
source /opt/ros/noetic/setup.bash
pick_ws="$HOME/.cache/sirius-pick-moveit"
mkdir -p "$pick_ws/src"
for pkg in flexiv_msgs flexiv_hardware flexiv_description flexiv_bringup flexiv_moveit_config; do
  ln -sfn "$PWD/flexiv_ros_ws/src/flexiv_ros/$pkg" "$pick_ws/src/$pkg"
done
catkin_make -C "$pick_ws" -DPYTHON_EXECUTABLE=/usr/bin/python3 -j2
```

## 只移动 TCP 的单点测试

`move_tcp_world.py` 是独立的末端移动测试，不读取任务文件，也不控制夹爪。它读取当前 TCP 姿态，保持当前姿态，把输入的世界坐标 XYZ 转到左臂基座坐标。执行前先做带控制器关节限位的连续 IK 预检，再逐个发送已检查的关节路点。默认使用世界与左臂基座原点重合、基座到世界 RPY `(-1.8326, 0, 0)` 的约定。

先用 `--dry-run` 检查转换：

```bash
python3.8 -m actions.model_client.move_tcp_world \
  --arm left --world-position X Y Z --dry-run
```

确认目标位置后执行移动：

```bash
python3.8 -m actions.model_client.move_tcp_world \
  --arm left --world-position X Y Z
```

默认限制目标距离当前 TCP 不超过 0.20 m，关节速度上限为 2°/秒。命令要求控制器已连接、急停已释放、机械臂停稳并处于 IDLE，不发送夹爪指令。

一次性快速抓取可不创建任务文件，直接用当前 TCP 作为本次返回起点：

```bash
python3.8 -m actions.model_client.pick_demo \
  --quick-run --arm left --object-position-m 0.2 0.2 -0.2
```

快速模式使用示例中的夹持点偏移、桌面方向和抬升高度，省略固定的 TCP 工作范围，以实时 TCP 为返回起点。运行前同样需要启动该侧的 MoveIt 与硬件驱动，并在终端加载工作空间。整条关节轨迹、关节余量和外力检查均生效，JSONL 保存在运行目录下的 `quick-pick-*.jsonl`。
