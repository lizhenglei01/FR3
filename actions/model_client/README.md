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

## 实机自动抓取示范

`pick_demo.py` 使用已登记的单侧 Flexiv 和 Grav。它固定 TCP 朝向，生成抬高、对准、下降、闭合和抬起动作。任务提供放置点时，还会搬运、松开并退回上方。
以下命令在 FR3 项目根目录运行。

```bash
python3 -m actions.model_client.pick_demo actions/model_client/pick_demo.example.json
```

这个命令只计算和打印轨迹，可以在普通 Python 3 环境运行。示例坐标仅供预览。实机执行使用机器人电脑的 Python 3.8 或 `piano` 环境。
先把夹爪示教到朝向桌面的起始姿态，停稳后读取活动 TCP：

```bash
python3 -m actions.model_client.pick_demo --read-tcp left
```

将示例另存为现场任务文件，删除其中的 `example_only`，用现场数据填写以下字段。

| 字段 | 填写内容 |
| --- | --- |
| `arm`、`frame` | 左臂用 `left`、`left_base`，右臂用 `right`、`right_base` |
| `start_tcp` | 读回的活动 TCP 位置（米）和 `xyzw` 四元数 |
| `object_position_m` | 在同一实机基座坐标系中测得的物体位置，也可每次用 `--object-position-m X Y Z` 指定 |
| `grasp_offset_base_m` | 从物体位置到抓取点的基座坐标偏移，可省略 |
| `tcp_to_grasp_point_m` | 从活动 TCP 到手指夹持中心的偏移，表示在 TCP 自身坐标系中 |
| `up_direction_base` | 实机基座坐标中垂直桌面向上的单位向量，侧装时用标定结果 |
| `tcp_min_m`、`tcp_max_m` | 已确认可以通行的 TCP 工作范围 |
| `clearance_m` | 物体上方的抬升余量 |
| `grasp_width_range_m` | 现场测得的夹稳时 Grav 开口范围 |
| `max_force_delta_n` | 相对起点的外力变化上限 |
| `place_point_m` | 可选的释放点，填写考虑了工件高度后夹持中心应到达的基座坐标 |

预览现场任务，核对起点、桌面上方方向和各段路径后，在机器人电脑执行：

```bash
python3 -m actions.model_client.pick_demo pick_job.json --execute --output pick_demo.jsonl
```

桌面、夹具和放置点固定时，可复用同一个任务模板里的 `start_tcp`。每次重新示范前，把机械臂回到示教起点并停稳，然后在命令里传这一次的物体坐标，单位为米：

```bash
python3 -m actions.model_client.pick_demo pick_job.json --object-position-m X Y Z --execute
```

未指定 `--output` 时，每次实机执行会在模板旁生成一份带时间戳的 JSONL。

执行依赖现场确认工作区内的通行路径。程序检查 TCP 坐标范围、实测起点和夹持开口；规划阶段只计算分段目标点。
JSONL 记录时间戳、指令、TCP、夹爪和外力反馈。动作完成表示该次序列走完，物体最终位置仍由现场观测确认。
普通放置使用一个目标点。Square 套柱需要额外标定插柱位姿、螺母孔相对夹爪的位姿和接触阶段。
