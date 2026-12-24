# 模型观测接入

从 FR3 根目录运行 `client.py`。三个模式互斥。

| 模式 | 反馈和策略 | 硬件控制 |
| --- | --- | --- |
| 默认或 `--dry-run` | 模拟观测、模拟动作，不连接 RDK 或网络 | 无 |
| `--live-dry-run` | Flexiv、Grav 反馈和 SIRIUS 实时推理 | 仅打印目标，不创建执行器，不使能、不切模式、不发运动或停止命令 |
| `--execute` | 实机反馈和 SIRIUS 实时推理 | 需核准标定，通过执行器检查后才下发 |

## 首次策略验证

在模型电脑运行下列命令。示例使用本机当前地址 `10.67.111.10`，现场请将两端的模型地址改为机械臂电脑可达的模型网卡 IP。服务端使用 TCP JSON 行协议，请仅在可信网络监听。

```bash
ROOT=/home/lzl/Documents/Codex/2026-12-02/https-github-com-lizhenglei01-fr3-https
S=/mnt/docker_disk/tmp/data/Sirius-master2
CKPT="$ROOT/outputs/square-side-mount-runs/square-itvn3o4c/square_side_mount/2026-12-23-16-35-48/models/model_epoch_200.pth"
PYTHONPATH="$ROOT/work/square_baseline/deps:$ROOT/work/square_baseline/runtime:$S" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl \
  /mnt/docker_disk/tmp/data/conda_envs/osworld/bin/python "$S/机器人通讯/server.py" \
  --checkpoint "$CKPT" --device cpu --host 10.67.111.10 --port 8765
```

看到模型加载成功并监听后，在机械臂电脑的 FR3 根目录运行。需要 Python 3.8 和 Flexiv RDK v0.9，请先确认控制柜没有被其他 RDK 或 ROS 进程占用。试跑无需启动 MoveIt 或运行抓取脚本。

```bash
python3.8 client.py --live-dry-run --source flexiv --arm left \
  --robot-ip 192.168.2.101 --local-ip 192.168.2.200 \
  --server-ip 10.67.111.10 --port 8765 --count 10 --print-observation \
  --square-calibration actions/model_client/square_calibration.side_mount.trial.json \
  --object-file actions/model_client/square_nut_virtual.json --fixed-object --bind-on-close-cmd
```

- 侧装试用标定的 `verified` 按用户确认设为 `true`。法兰局部 +Z 方向 15 cm 依据 2026-12-24 左臂 RDK 活动 TCP 反馈设置，不叠加控制柜 TCP。夹爪闭合死区 0.025 m、开口映射 0.080 m 和抓稳宽度 0.030-0.060 m 为用户认可配置。
- 每帧按实测法兰和标定计算末端位姿。世界原点为左臂基座，基座到世界绕 X 轴旋转 −105°。实测开口按标定范围线性映射并限制到 Panda 双指行程。`maxWidth=0` 时拒绝构造观测。发送的四项观测共 23 维，顶层另附 `gripper_state`。
- 虚拟螺母在 `square_world` 中平放于 `[0.45, 0.17, -0.31]` m。文件时间戳为占位值，`--fixed-object` 仅在内存中同步到本帧采样。实时跟踪时去掉此参数并提供同一时基的位姿，超过 `object_max_skew_s` 拒绝该帧。
- 只读时 `--bind-on-close-cmd` 按合爪预测在内存中绑定虚拟螺母，随实测末端移动，松爪预测解除绑定。它不代表已抓稳。没有实测移动时不会沿预测轨迹推进，去掉此选项可始终使用文件位姿。
- 逐帧查看 `raw_action`、`action_clipped`、`action` 及 `gripper`。仅只读联调将有限越界分量截到 `[-1, 1]` 供预览，执行仍拒绝越界。维数错误或非有限值会中断。`target_eef_base` 是按 OSC_POSE 换算的基座系目标，`limited_target_eef_base` 另应用 10 mm 和 0.1 rad 的单步模长上限，格式均为位置（米）和 xyzw 四元数。两者均未下发，`hardware_writes` 为 0。只读联调不检查整条路径的可执行性。
- `--count 0` 持续读取，按 Ctrl+C 退出。`机械臂通讯/client.py` 复用同一客户端。

## 执行限制

执行时必须提供匹配手臂的标定及物体文件。仅接受 `example_only: false` 且 `verified: true` 的用户确认标定。还需核对外力与限位阈值、控制模式及 Grav 行为。RDK 的夹爪力反馈带符号，正数表示张开力，负数表示闭合力。抓稳接触阈值按力值绝对值判断。执行器要求控制器已处于 NRT Cartesian Motion Force 模式。默认须连续收到稳定的夹稳宽度反馈才绑定。执行时 `--bind-on-close-cmd` 依据发出的合爪命令估计随动，跳过夹稳宽度和稳定帧检查，可能空夹误绑。它不跳过标定或运动保护。

模型执行入口的外力保护默认是 40 N，检查基座系外力向量的模长。可为单次运行指定 `--max-external-force-n N` 覆盖，例如 `--max-external-force-n 45`。控制器急停、就绪、TCP 标定和关节限位检查独立生效。MoveIt 抓取入口的 `--max-force-delta-n` 检查的是运行期间相对初始反馈的外力变化，属于另一项保护。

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
