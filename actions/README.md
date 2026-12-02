# 功能模块索引

每个功能在自己的目录中维护，可单独启动和修改。

| 模块 | 入口 | 作用 |
| --- | --- | --- |
| `basic_control/` | `backhome.py` | 状态、故障、夹爪和项目 Home |
| `model_client/` | 项目根目录 `client.py` | 读取单臂反馈，发送模型观测并显示动作 |
| `ros_control/piano_motion/actions/system_control/` | `real_control.launch` | 实体硬件、控制器、MoveIt、RViz |
| `ros_control/piano_motion/actions/vertical_pose/` | `vertical_preview.py` | 竖直姿态规划、预览、执行、返回 Home |

模块之间只通过 ROS 接口或 `common/` 中的共享配置关联。新增动作时创建新的独立目录；不要把动作逻辑加入其他模块的实现文件。

## 新增功能约定

1. 为功能创建独立目录，并在目录内放置实现、配置、launch 和局部 README。
2. 仅把确实被多个功能使用的数据放进 `common/`。
3. ROS 功能在 `piano_motion/actions/<功能名>/` 开发，并在 `piano_motion/launch/` 添加一个薄入口。
4. 模块内部 launch 文件使用唯一名称，避免 `roslaunch` 递归搜索时产生同名歧义。
5. 一个功能的参数和配置保存在自己的目录中，避免修改时影响其他动作。
