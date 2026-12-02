#!/usr/bin/env python3
"""Flexiv RDK 0.9 status and user-defined home control for one or both arms."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import math
from pathlib import Path
import sys
import threading
import time


if sys.version_info[:2] != (3, 8):
    raise SystemExit("Flexiv RDK v0.9 需要 Python 3.8；请激活 piano 环境")
try:
    import flexivrdk
except ImportError as exc:
    raise SystemExit(f"无法加载 Flexiv RDK：{exc}；请在 piano 环境中安装本地 RDK 包")


ROBOT_IPS = {"left": "192.168.2.101", "right": "192.168.2.102"}
HOME_FILE = Path(__file__).resolve().parents[2] / "common" / "home_positions.json"
HOME_JOINT_TOLERANCE_RAD = 0.005


def wait_until(predicate, seconds, description, cancel_event=None):
    deadline = time.monotonic() + seconds
    while not predicate():
        if cancel_event is not None and cancel_event.is_set():
            raise RuntimeError(f"另一机械臂失败，停止等待{description}")
        if time.monotonic() >= deadline:
            raise TimeoutError(f"等待{description}超时（{seconds} 秒）")
        time.sleep(0.2)


def read_home(arm, robot):
    with HOME_FILE.open(encoding="utf-8") as file:
        home = json.load(file)[arm]
    info = robot.info()
    if info.serialNum != home["serial"]:
        raise RuntimeError(f"设备序列号与记录的 {arm} home 不符，拒绝运动")
    q = home["q_rad"]
    if len(q) != info.DOF or not all(math.isfinite(v) for v in q):
        raise RuntimeError("home_positions.json 中的关节目标无效")
    if any(not lower <= target <= upper for target, lower, upper in zip(q, info.qMin, info.qMax)):
        raise RuntimeError("记录的 home 关节位置超出机械臂限位")
    return q


def primitive_reached_target(robot):
    for state in robot.getPrimitiveStates():
        words = state.split()
        if words and words[0] == "reachedTarget":
            return words[-1] == "1"
    return False


def joints_within_home_tolerance(robot, target_q):
    states = flexivrdk.RobotStates()
    robot.getRobotStates(states)
    return len(states.q) == len(target_q) and all(abs(actual - target) <= HOME_JOINT_TOLERANCE_RAD
               for actual, target in zip(states.q, target_q))


def gripper_fully_open(gripper, target_width):
    state = flexivrdk.GripperStates()
    gripper.getGripperStates(state)
    return not state.isMoving and state.width >= target_width - 0.002


def print_gripper_status(gripper, arm):
    state = flexivrdk.GripperStates()
    gripper.getGripperStates(state)
    print(f"{arm} gripper: width={state.width:.4f} m, "
          f"maxWidth={state.maxWidth:.4f} m, force={state.force:.2f} N, "
          f"isMoving={state.isMoving}")


def read_gripper_max_width(gripper):
    state = flexivrdk.GripperStates()
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        gripper.getGripperStates(state)
        if math.isfinite(state.maxWidth) and 0 < state.maxWidth <= 0.11:
            return state.maxWidth
        time.sleep(0.2)
    raise RuntimeError(
        f"RDK 夹爪状态 width={state.width:.4f} m、maxWidth={state.maxWidth:.4f} m，"
        "未提供有效最大开口。请按 Elements 版本检查 Grav："
        "2.x 在 Settings → Tool 应用 GripperFlexiv 并重启机器人；"
        "3.x 在 Settings → Device 启用 Flexiv-GN01 或 GripperFlexivModbus。"
        "未执行关节运动"
    )


def find_faulted_arms(arms, local_ip):
    """Return faulted arms without enabling or commanding either robot."""
    faulted = []
    for arm in arms:
        robot = flexivrdk.Robot(ROBOT_IPS[arm], local_ip)
        if not robot.isConnected():
            raise RuntimeError(f"无法连接 {arm} 机械臂 ({ROBOT_IPS[arm]})")
        if robot.isFault():
            faulted.append(arm)
    return faulted


def recover_faults_interactively(arms, local_ip):
    """Offer one terminal choice before a motion action when faults exist."""
    faulted = find_faulted_arms(arms, local_ip)
    if not faulted:
        return

    names = "、".join(faulted)
    print(f"检测到机械臂故障：{names}")
    print("这通常发生在 ROS 实时控制进程被 Ctrl+C 或异常中断之后。")
    if not sys.stdin.isatty():
        raise RuntimeError(
            "当前不是交互终端，不能确认故障恢复；"
            "请手动运行 python backhome.py both clear-fault 后重试"
        )

    while True:
        choice = input(
            "确认现场安全且急停已释放后，输入 r 清除故障并继续，"
            "输入 a 中止程序 [r/a]: "
        ).strip().lower()
        if choice in ("r", "recover"):
            break
        if choice in ("a", "abort", "q", "quit"):
            raise RuntimeError("用户选择中止；未使能机械臂，也未发送运动命令")
        print("输入无效，请输入 r 或 a")

    for arm in faulted:
        run_arm(arm, "clear-fault", local_ip)
    print("相关机械臂故障均已清除，继续执行原动作")


def run_arm(arm, action, local_ip, barrier=None, cancel_event=None):
    robot = flexivrdk.Robot(ROBOT_IPS[arm], local_ip)
    if not robot.isConnected():
        raise RuntimeError(f"无法连接 {arm} 机械臂 ({ROBOT_IPS[arm]})")

    states = flexivrdk.RobotStates()
    robot.getRobotStates(states)
    estop_released = robot.isEstopReleased()
    operational = robot.isOperational(False)
    print(f"{arm}: IP={ROBOT_IPS[arm]}, fault={robot.isFault()}, "
          f"estopReleased={estop_released}, operational={operational}, q(rad)={list(states.q)}")
    if action == "status":
        return
    if action == "gripper-status":
        print_gripper_status(flexivrdk.Gripper(robot), arm)
        if not estop_released or not operational:
            print("机械臂尚未就绪；此时夹爪状态为零不能单独判定夹爪故障")
        return
    if action == "clear-fault":
        if not robot.isFault():
            print(f"{arm}: 当前没有故障")
            return
        if not estop_released:
            raise RuntimeError("急停未释放，不能清除故障")
        robot.clearFault()
        wait_until(lambda: not robot.isFault(), 10, "故障清除")
        print(f"{arm}: 故障已清除；未使能机械臂，也未发送运动命令")
        return

    if robot.isFault():
        raise RuntimeError(
            f"机械臂有故障；确认现场安全和急停已释放后运行 "
            f"python backhome.py {arm} clear-fault。程序不会在 home 动作中自动清除故障"
        )
    if not robot.isEstopReleased():
        raise RuntimeError("急停未释放，不能复位")
    if robot.isBusy():
        raise RuntimeError("机械臂正在执行任务，不能复位")

    target_q = read_home(arm, robot) if action == "home" else None
    gripper = None
    try:
        robot.enable()
        wait_until(lambda: robot.isOperational(False), 30, "机械臂进入可操作状态", cancel_event)
        robot.setMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
        gripper = flexivrdk.Gripper(robot)
        max_width = read_gripper_max_width(gripper)
        if barrier is not None:
            barrier.wait(timeout=45)
        if cancel_event is not None and cancel_event.is_set():
            raise RuntimeError("另一机械臂预检失败，取消运动")

        if action == "home":
            target_deg = " ".join(f"{math.degrees(q):.6f}" for q in target_q)
            print(f"{arm}: 移动到记录的关节位置，随后打开夹爪")
            robot.executePrimitive(f"MoveJ(target={target_deg})")
            wait_until(lambda: primitive_reached_target(robot)
                       and joints_within_home_tolerance(robot, target_q),
                       120, "MoveJ 到达记录的关节位置", cancel_event)
            robot.stop()

            if not joints_within_home_tolerance(robot, target_q):
                raise RuntimeError("关节位置未达到记录的 home 位置")
            if robot.isFault():
                raise RuntimeError("机械臂运动期间出现故障")

            robot.setMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
        if cancel_event is not None and cancel_event.is_set():
            raise RuntimeError("另一机械臂失败，取消夹爪运动")
        gripper.move(max_width, 0.05, 20)
        wait_until(lambda: gripper_fully_open(gripper, max_width), 15,
                   "夹爪完全打开", cancel_event)
        print(f"{arm}: {action} 完成；夹爪开口 {max_width:.4f} m")
    except Exception:
        if cancel_event is not None:
            cancel_event.set()
        if barrier is not None:
            barrier.abort()
        raise
    finally:
        try:
            if gripper is not None:
                gripper.stop()
        finally:
            robot.stop()


def main():
    parser = argparse.ArgumentParser(description="Flexiv 双臂状态读取与用户定义的 home 复位")
    parser.add_argument("arm", choices=(*ROBOT_IPS, "both"), help="left、right 或 both")
    parser.add_argument(
        "action",
        choices=("status", "gripper-status", "clear-fault", "gripper-open", "home"),
        help=("status/gripper-status 只读；clear-fault 仅清除故障；"
              "gripper-open 仅打开夹爪；home 复位机械臂并打开夹爪"),
    )
    parser.add_argument("--local-ip", default="192.168.2.200", help="电脑有线网口 IP")
    args = parser.parse_args()

    target_arms = tuple(ROBOT_IPS) if args.arm == "both" else (args.arm,)
    if args.action in ("home", "gripper-open"):
        recover_faults_interactively(target_arms, args.local_ip)

    if args.arm != "both":
        run_arm(args.arm, args.action, args.local_ip)
        return

    if args.action in ("status", "gripper-status", "clear-fault"):
        for arm in ROBOT_IPS:
            run_arm(arm, args.action, args.local_ip)
        return

    cancel_event = threading.Event()
    barrier = threading.Barrier(len(ROBOT_IPS))
    failures = {}
    with ThreadPoolExecutor(max_workers=len(ROBOT_IPS)) as executor:
        futures = {executor.submit(run_arm, arm, args.action, args.local_ip,
                                   barrier, cancel_event): arm for arm in ROBOT_IPS}
        for future in as_completed(futures):
            try:
                future.result()
            except Exception as exc:
                cancel_event.set()
                barrier.abort()
                failures[futures[future]] = str(exc)
    if failures:
        raise RuntimeError(f"双臂操作未全部完成：{failures}")


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        raise SystemExit(f"操作失败：{exc}") from exc
