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
