# 共享配置

此目录只存放多个功能共同依赖的数据。

- `home_positions.json`：左右臂项目 Home 关节角及设备序列号。

修改这里的数据会同时影响 `basic_control` 的 Home 动作和 `vertical_pose` 的返回 Home 规划。
