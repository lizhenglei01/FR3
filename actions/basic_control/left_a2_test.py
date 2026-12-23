"""按有符号角度增量移动左臂 A1–A7，默认只读预览。"""

import argparse
import math
import time

from actions.model_client.observations import ROBOT_IPS, load_rdk


rdk = load_rdk()
START = tuple(map(math.radians, (-5.414, -60.512, -16.018, 117.319, 163.326, -23.137, -129.995)))
A2 = 1
TARGET = math.radians(-40.51)
TOLERANCE = math.radians(0.25)
MAX_SPEED = math.radians(2)
JOINT_LIMIT_MARGIN = math.radians(-10)
JOINT_NAMES = tuple(f"A{i}" for i in range(1, 8))


def parse_deltas(names, degrees):
    if degrees is None:
        if names is not None:
            raise ValueError("--joint 需要配合 --delta-deg 使用")
        return None
    if names is None:
        names = JOINT_NAMES if len(degrees) == 7 else ("A2",)
    if len(names) != len(degrees):
        raise ValueError("关节和增量须一一对应；省略 --joint 时请给一个 A2 增量或七个 A1–A7 增量")
    if len(set(names)) != len(names):
        raise ValueError("同一个关节只能指定一次")
    if not all(map(math.isfinite, degrees)):
        raise ValueError("角度增量必须是有限数值")
    return {JOINT_NAMES.index(name): value for name, value in zip(names, degrees)}


def read(robot):
    if not robot.isConnected() or robot.isFault() or robot.isRecoveryState() or not robot.isEstopReleased():
        raise RuntimeError("连接、故障、恢复或急停状态不允许运动")
    state = rdk.RobotStates()
    robot.getRobotStates(state)
    for values, count in ((state.q, 7), (state.dq, 7), (state.tau, 7), (state.extWrenchInBase, 6)):
        if len(values) != count or not all(map(math.isfinite, values)):
            raise RuntimeError("控制器反馈无效")
    return state


def test_move(robot, execute, delta_deg=None):
    if isinstance(delta_deg, (int, float)):
        delta_deg = parse_deltas(None, [delta_deg])
    info = robot.info()
    if info.serialNum != "Rizon 4-062493" or robot.getMode() != rdk.Mode.IDLE or not robot.isStopped():
        raise RuntimeError("需要指定的左臂停稳在 IDLE")
    initial = read(robot)
    check_joint_limit_margin(initial, info, "当前")
    if delta_deg is None:
        goals = {A2: TARGET}
    else:
        goals = {i: initial.q[i] + math.radians(value) for i, value in delta_deg.items()}
    reference = START if delta_deg is None else tuple(initial.q)
    for i, angle in goals.items():
        print(f"A{i+1} 当前 {math.degrees(initial.q[i]):.3f}°，"
              f"增量 {math.degrees(angle - initial.q[i]):+.3f}°，"
              f"目标 {math.degrees(angle):.3f}°", flush=True)
        if not info.qMin[i] < angle < info.qMax[i]:
            raise ValueError(f"A{i+1} 目标超出控制器允许范围")
    if all(abs(initial.q[i] - angle) <= TOLERANCE for i, angle in goals.items()):
        print("已在到位容差内")
        return
    if any(abs(q - ref) > math.radians(1) for q, ref in zip(initial.q, reference)):
        raise RuntimeError("当前关节姿态已偏离本次确认的起点")

    def check_load(state):
        if any(abs(t) >= 0.9 * limit for t, limit in zip(state.tau, info.tauMax)):
            raise RuntimeError("关节力矩接近控制器限值")
        wrench = state.extWrenchInBase
        base = initial.extWrenchInBase
        if math.dist(wrench[:3], base[:3]) > 12 or math.dist(wrench[3:], base[3:]) > 3:
            raise RuntimeError("TCP 外力变化超过 12 N 或外力矩变化超过 3 N·m")

    check_load(initial)
    if not execute:
        print("只读预览完成")
        return
    try:
        if not robot.isOperational(False):
            robot.enable()
            deadline = time.monotonic() + 30
            while not robot.isOperational(False):
                check_load(read(robot))
                if time.monotonic() >= deadline:
                    raise TimeoutError("使能超时")
                time.sleep(0.05)
        start = read(robot)
        check_load(start)
        check_joint_limit_margin(start, info, "使能后")
        if any(abs(q - ref) > math.radians(1) for q, ref in zip(start.q, reference)):
            raise RuntimeError("使能后的姿态偏离确认起点")
        target = list(start.q)
        moving = {i for i, angle in goals.items() if angle != initial.q[i]}
        for i in moving:
            target[i] = goals[i]
        if not all(lo <= q <= hi for q, lo, hi in zip(target, info.qMin, info.qMax)):
            outside = [
                f"A{i+1}={math.degrees(q):.2f}°"
                for i, (q, lo, hi) in enumerate(zip(target, info.qMin, info.qMax))
                if not lo <= q <= hi
            ]
            raise RuntimeError(
                "目标仍有超出控制器硬限位的关节：" + ", ".join(outside)
                + "；只允许将越限关节移回限位内的目标"
            )
        robot.setMode(rdk.Mode.NRT_JOINT_POSITION)
        check_load(read(robot))
        bounds = [sorted((q, dest)) for q, dest in zip(start.q, target)]
        robot.sendJointPosition(target, [0.0] * 7, [0.0] * 7, [MAX_SPEED] * 7, [math.radians(4)] * 7)
        travel = max(hi - lo for lo, hi in bounds)
        deadline = time.monotonic() + max(30, travel / MAX_SPEED + 20)
        stable = 0
        previous_feedback = list(start.q)
        while time.monotonic() < deadline:
            state = read(robot)
            check_load(state)
            check_joint_limit_margin(state, info, "运动中")
            if robot.getMode() != rdk.Mode.NRT_JOINT_POSITION or not robot.isOperational(False):
                raise RuntimeError("关节控制状态变化")
            for i, (lower, upper) in enumerate(bounds):
                margin = math.radians(0.5 if i in moving else 1)
                if not lower - margin <= state.q[i] <= upper + margin:
                    raise RuntimeError(f"A{i+1} 超出预期行程")
                if state.q[i] < info.qMin[i] and state.q[i] < previous_feedback[i] - math.radians(0.05):
                    raise RuntimeError(f"A{i+1} 已在下限外且仍向外运动，停止关节指令")
                if state.q[i] > info.qMax[i] and state.q[i] > previous_feedback[i] + math.radians(0.05):
                    raise RuntimeError(f"A{i+1} 已在上限外且仍向外运动，停止关节指令")
            reached = all(abs(state.q[i] - target[i]) <= TOLERANCE and
                          abs(state.dq[i]) < math.radians(0.2) for i in moving)
            stable = stable + 1 if reached else 0
            if stable >= 5:
                break
            previous_feedback = list(state.q)
            time.sleep(0.05)
        else:
            raise TimeoutError("等待关节到位超时")
    finally:
        robot.stop()
    final = read(robot)
    print("停机后实测", "  ".join(f"A{i+1} {math.degrees(q):.3f}°" for i, q in enumerate(final.q)))
    if not robot.isStopped() or any(
        abs(q - target[i]) > (TOLERANCE if i in moving else math.radians(1))
        for i, q in enumerate(final.q)
    ):
        raise RuntimeError("停机后未确认到位")


def check_joint_limit_margin(state, info, stage):
    for index, (angle, lower, upper) in enumerate(zip(state.q, info.qMin, info.qMax)):
        margin = min(angle - lower, upper - angle)
        if margin < JOINT_LIMIT_MARGIN:
            raise RuntimeError(
                f"{stage} A{index+1} 距关节限位仅 {math.degrees(margin):.2f}°，"
                f"小于配置余量 {math.degrees(JOINT_LIMIT_MARGIN):.1f}°，禁止关节运动"
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joint", type=str.upper, choices=JOINT_NAMES, nargs="+", action="extend",
                        help="关节名称，顺序与 --delta-deg 对应")
    parser.add_argument("--delta-deg", type=float, metavar="DEGREES", nargs="+", action="extend",
                        help="有符号角度增量；省略 --joint 时一个值对应 A2，七个值对应 A1–A7")
    parser.add_argument("--execute", action="store_true", help="执行实机运动，省略时只读预览")
    args = parser.parse_args()
    try:
        deltas = parse_deltas(args.joint, args.delta_deg)
    except ValueError as error:
        parser.error(str(error))
    robot = rdk.Robot(ROBOT_IPS["left"], "192.168.2.200")
    try:
        test_move(robot, args.execute, deltas)
    finally:
        robot.disconnect()
