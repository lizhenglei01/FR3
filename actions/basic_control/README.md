# basic_control

使用官方 Flexiv RDK v0.9 实现状态读取、故障清除、夹爪打开和单臂/双臂 Home。

```bash
conda activate piano
cd /home/robotpc/lsw/flexiv_arm
python actions/basic_control/backhome.py both status
python actions/basic_control/backhome.py both home
```

执行 `home` 或 `gripper-open` 前，如果检测到 fault，交互终端会提示：

- 输入 `r`：清除涉及机械臂的故障，全部恢复成功后继续原动作。
- 输入 `a`：立即中止，不使能机械臂且不发送运动命令。

重定向输入、后台任务等非交互运行不会自动恢复故障，而是直接中止。

顶层 `backhome.py` 是指向本模块的兼容入口。
