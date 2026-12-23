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

## 左臂关节增量

在项目根目录使用系统 Python 3.8 或 `piano` 环境运行。脚本优先加载已安装的 RDK，也可自动加载仓库自带的版本。下面三条命令分别预览单关节、指定多个关节、按 A1 至 A7 顺序输入全部七个增量。

```bash
python3 -m actions.basic_control.left_a2_test --joint A7 --delta-deg -5
python3 -m actions.basic_control.left_a2_test --joint A2 A7 --delta-deg +3 -5
python3 -m actions.basic_control.left_a2_test --delta-deg 0 +3 0 0 0 0 -5
```

增量单位为度，每次从本次启动时的实测位置计算。确认各关节目标和整臂扫动空间后，在所选命令末尾加 `--execute` 执行。多个目标通过一条七轴关节位置指令下发，各轴速度上限为 2°/秒；省略的关节和零增量关节保持使能后的实测位置。再次执行会再次应用增量。脚本检查关节限位、力反馈和跟踪状态，现场障碍物需由操作员确认。

省略 `--joint` 且只给一个增量时沿用原 A2 用法。两个参数都省略时沿用原测试起点和 A2 固定目标 −40.51°。
