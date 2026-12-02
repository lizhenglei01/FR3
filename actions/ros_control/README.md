# ros_control

此目录集成 ROS Noetic 功能包 `piano_motion`。Catkin 工作区中的
`ros_ws/src/piano_motion` 指向这里，因此功能代码只有一份。

功能模块位于 `piano_motion/actions/`：

- `system_control`：实体双臂硬件、控制器、MoveIt 和 RViz。
- `vertical_pose`：竖直向下候选姿态、轨迹显示、分步执行和返回 Home。

顶层 `piano_motion/launch/` 仅保留稳定的兼容启动入口。

`patches/flexiv_hardware_graceful_shutdown.patch` 记录了已经应用到原
`flexiv_ros_ws` 的退出修复。它让硬件节点在 ROS 关闭时先调用 RDK
`stop()` 进入 Idle，再销毁连接，避免正常 `Ctrl+C` 触发 Timeliness
Monitor fault。若重新检出或重新替换原 Flexiv ROS 工作区，需要重新应用该补丁并编译 `flexiv_hardware`。
