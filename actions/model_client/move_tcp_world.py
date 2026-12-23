"""Move the Flexiv TCP to one world-frame XYZ target without using the gripper."""

import argparse
import math
import time

import numpy as np
from scipy.spatial.transform import Rotation

from actions.model_client.observations import ROBOT_IPS, load_rdk
from actions.model_client.joint_preflight import (
    ORIENTATION_TOLERANCE_RAD,
    POSITION_TOLERANCE_M,
    pose as kinematic_pose,
    validate_path,
)


def quaternion_from_rpy(roll, pitch, yaw):
    half_roll, half_pitch, half_yaw = roll / 2, pitch / 2, yaw / 2
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def conjugate(quaternion):
    x, y, z, w = quaternion
    return [-x, -y, -z, w]


def multiply(left, right):
    x, y, z, w = left
    a, b, c, d = right
    return [
        w * a + x * d + y * c - z * b,
        w * b - x * c + y * d + z * a,
        w * c + x * b - y * a + z * d,
        w * d - x * a - y * b - z * c,
    ]


def rotate(quaternion, vector):
    return multiply(multiply(quaternion, [*vector, 0.0]), conjugate(quaternion))[:3]


def finite_xyz(values):
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError("世界坐标必须是三个有限数值")
    return values


def read_states(robot, rdk):
    if not robot.isConnected():
        raise RuntimeError("机械臂连接已断开")
    states = rdk.RobotStates()
    robot.getRobotStates(states)
    pose = list(states.tcpPose)
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("控制器未提供有效 TCP 位姿")
    norm = math.sqrt(sum(value * value for value in pose[3:]))
    if abs(norm - 1.0) > 0.01:
        raise RuntimeError("控制器 TCP 四元数无效")
    pose[3:] = [value / norm for value in pose[3:]]
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world-position", nargs=3, required=True, type=float,
                        metavar=("X", "Y", "Z"),
                        help="目标 TCP 在世界坐标系中的位置，单位米")
    parser.add_argument("--arm", choices=tuple(ROBOT_IPS), default="left")
    parser.add_argument("--robot-ip", help="覆盖控制柜 IP")
    parser.add_argument("--local-ip", default="192.168.2.200")
    parser.add_argument("--base-to-world-rpy", nargs=3, type=float,
                        default=(-1.8326, 0.0, 0.0), metavar=("ROLL", "PITCH", "YAW"),
                        help="基座到世界的 RPY，单位弧度，默认左臂模型值")
    parser.add_argument("--speed", type=float, default=0.02,
                        help="TCP 最大线速度，单位米每秒")
    parser.add_argument("--max-distance", type=float, default=0.20,
                        help="相对当前 TCP 的最大位移，单位米")
    parser.add_argument("--timeout", type=float,
                        help="等待 TCP 到达目标的秒数，默认按距离和速度估算")
    parser.add_argument("--dry-run", action="store_true",
                        help="只读取 TCP 并显示转换结果，不下发运动")
    args = parser.parse_args()
    target_world = finite_xyz(args.world_position)
    if (args.speed <= 0 or args.max_distance <= 0
            or (args.timeout is not None and args.timeout <= 0)):
        raise ValueError("speed、max-distance 和 timeout 必须大于 0")

    rdk = load_rdk()
    robot = rdk.Robot(args.robot_ip or ROBOT_IPS[args.arm], args.local_ip)
    try:
        current = read_states(robot, rdk)
        robot_states = rdk.RobotStates()
        robot.getRobotStates(robot_states)
        info = robot.info()
        base_to_world = quaternion_from_rpy(*args.base_to_world_rpy)
        world_to_base = conjugate(base_to_world)
        target_base = rotate(world_to_base, target_world)
        current_world = rotate(base_to_world, current[:3])
        displacement = math.sqrt(sum(
            (target_base[index] - current[index]) ** 2 for index in range(3)
        ))
        print(f"当前 TCP 基座坐标（米）: {current[:3]}")
        print(f"当前 TCP 世界坐标（米）: {current_world}")
        print(f"目标 TCP 世界坐标（米）: {target_world}")
        print(f"目标 TCP 基座坐标（米）: {target_base}")
        print(f"目标位移（米）: {displacement:.6f}")
        if displacement > args.max_distance:
            raise RuntimeError(
                f"目标距离当前 TCP {displacement:.3f} m，超过 max-distance={args.max_distance:.3f} m"
            )
        _, current_rotation = kinematic_pose(robot_states.tcpPose)
        def plan_joint_path(states):
            return validate_path(
                states,
                [(target_base, current_rotation, "tcp_target")],
                info.qMin, info.qMax,
                minimum_margin_rad=math.radians(10),
            )

        path_check = plan_joint_path(robot_states)
        if args.dry_run:
            print(
                f"运动前关节路径预检通过，预计最小限位余量 "
                f"{path_check['minimum_joint_limit_margin_deg']:.1f}°，"
                f"共 {len(path_check['joint_path'])} 个关节路点"
            )
            return
        if robot.isFault():
            raise RuntimeError("机械臂存在故障，未发送运动命令")
        if not robot.isEstopReleased():
            raise RuntimeError("急停未释放，未发送运动命令")
        if robot.getMode() != rdk.Mode.IDLE or not robot.isStopped():
            raise RuntimeError("机械臂需要处于停稳的 IDLE 模式，未发送运动命令")

        robot.enable()
        deadline = time.monotonic() + 30
        while not robot.isOperational(False):
            if time.monotonic() >= deadline:
                raise TimeoutError("等待机械臂进入可操作状态超时")
            time.sleep(0.1)
        robot.setMode(rdk.Mode.NRT_JOINT_POSITION)
        robot_states = rdk.RobotStates()
        robot.getRobotStates(robot_states)
        current = read_states(robot, rdk)
        target_base = rotate(world_to_base, target_world)
        displacement = math.sqrt(sum(
            (target_base[index] - current[index]) ** 2 for index in range(3)
        ))
        if displacement > args.max_distance:
            raise RuntimeError("切换模式后目标距离超出 max-distance，未发送关节路点")
        _, current_rotation = kinematic_pose(robot_states.tcpPose)
        path_check = validate_path(
            robot_states,
            [(target_base, current_rotation, "tcp_target")],
            info.qMin, info.qMax,
            minimum_margin_rad=math.radians(10),
        )
        current_q = np.asarray(robot_states.q, dtype=float)
        joint_speed = math.radians(2)
        joint_acceleration = math.radians(4)
        for index, waypoint in enumerate(path_check["joint_path"], start=1):
            target_q = np.asarray(waypoint["q_rad"], dtype=float)
            if (robot.isFault() or not robot.isEstopReleased()
                    or not robot.isOperational(False)
                    or robot.getMode() != rdk.Mode.NRT_JOINT_POSITION):
                raise RuntimeError("控制器状态改变，停止后续关节路点")
            states = rdk.RobotStates()
            robot.getRobotStates(states)
            actual_q = np.asarray(states.q, dtype=float)
            if (np.any(actual_q < info.qMin) or np.any(actual_q > info.qMax)
                    or np.min(np.minimum(actual_q-info.qMin, info.qMax-actual_q))
                    < math.radians(10)):
                raise RuntimeError("实测关节接近控制器限位，停止后续关节路点")
            if np.max(np.abs(target_q-actual_q)) <= math.radians(0.08):
                continue
            robot.sendJointPosition(
                target_q.tolist(), [0.0]*7, [0.0]*7,
                [joint_speed]*7, [joint_acceleration]*7,
            )
            deadline = time.monotonic()+max(5.0, np.max(np.abs(target_q-actual_q))/joint_speed*3+3)
            stable = 0
            while time.monotonic() < deadline:
                if (robot.isFault() or not robot.isEstopReleased()
                        or not robot.isOperational(False)
                        or robot.getMode() != rdk.Mode.NRT_JOINT_POSITION):
                    raise RuntimeError("控制器状态改变，停止后续关节路点")
                robot.getRobotStates(states)
                actual_q = np.asarray(states.q, dtype=float)
                actual_dq = np.asarray(states.dq, dtype=float)
                margins = np.minimum(actual_q-info.qMin, info.qMax-actual_q)
                if np.any(margins < math.radians(10)):
                    raise RuntimeError("实测关节进入 10° 限位保护区，停止后续关节路点")
                if (np.any(actual_q < np.minimum(target_q, current_q)-math.radians(0.5))
                        or np.any(actual_q > np.maximum(target_q, current_q)+math.radians(0.5))):
                    raise RuntimeError(f"第 {index} 个路点实测关节偏离预检区间")
                reached = (np.max(np.abs(actual_q-target_q)) <= math.radians(0.15)
                           and np.max(np.abs(actual_dq)) <= math.radians(0.25))
                stable = stable+1 if reached else 0
                if stable >= 3:
                    break
                time.sleep(0.05)
            else:
                raise TimeoutError(f"第 {index} 个关节路点等待超时")
            current_q = target_q
        if not robot.isStopped():
            robot.stop()
        final = read_states(robot, rdk)
        final_position = final[:3]
        final_rotation = Rotation.from_quat(
            [final[4], final[5], final[6], final[3]]
        )
        position_error = math.dist(final_position, target_base)
        orientation_error = (current_rotation.inv()*final_rotation).magnitude()
        if (position_error > POSITION_TOLERANCE_M
                or orientation_error > ORIENTATION_TOLERANCE_RAD):
            raise RuntimeError(
                f"TCP 目标未确认：位置误差 {position_error*1000:.1f} mm，"
                f"姿态误差 {math.degrees(orientation_error):.2f}°"
            )
        print(f"TCP 已到目标附近，位置误差 {position_error:.4f} m")
    finally:
        if not args.dry_run:
            robot.stop()
        robot.disconnect()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, TimeoutError, ValueError, OSError) as error:
        raise SystemExit(f"TCP 移动测试结束：{error}") from error
