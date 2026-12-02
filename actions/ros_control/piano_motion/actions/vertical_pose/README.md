# vertical_pose

独立实现“双臂 Grav 竖直向下 → 返回项目 Home”。

- `scripts/vertical_preview.py`：FK、IK、规划、显示、分步和执行逻辑。
- `launch/vertical_pose_fake_impl.launch`：fake controller 与 RViz。
- `launch/vertical_pose_impl.launch`：动作参数和 Python 节点。
- `config/fake_controllers.yaml`：本功能的 fake controller 配置。
- `legacy/vertical_preview.cpp`：早期 C++ 版本，仅作参考，不参与构建。

通过功能包顶层兼容入口启动：

```bash
source /home/robotpc/lsw/flexiv_arm/setup_ros.sh
roslaunch piano_motion vertical_preview.launch execute:=false
```
