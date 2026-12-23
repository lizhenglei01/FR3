"""保持左臂 TCP 原位，将指尖（工具 +Z）转向世界 −Z。"""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from actions.basic_control.left_a2_test import MAX_SPEED, read, rdk
from actions.model_client.observations import ROBOT_IPS
from actions.model_client.joint_preflight import validate_path
from actions.model_client.pick_demo import positive, vector

ROOT = Path(__file__).resolve().parents[2]
MAX_DRIFT = 0.10  # TCP 与本次起点之间的最大距离，单位米
MIN_MARGIN = math.radians(10)


def pose(values):
    data = np.asarray(values)
    if data.shape != (7,) or not np.isfinite(data).all() or abs(np.linalg.norm(data[3:]) - 1) > .01:
        raise RuntimeError("位姿反馈无效")
    return data[:3], Rotation.from_quat(data[[4, 5, 6, 3]])


def plan(initial, down, lo, hi):
    pos, measured = pose(initial.tcpPose)
    tip = measured.apply([0, 0, 1])
    axis = np.cross(tip, down)
    angle = math.atan2(np.linalg.norm(axis), np.dot(tip, down))
    print(f"指尖与世界正下方夹角 {math.degrees(angle):.2f}°", flush=True)
    if angle <= math.radians(2):
        return []
    if np.linalg.norm(axis) < 1e-6:
        raise RuntimeError("指尖正朝上，转动轴需要另行规划")
    axis /= np.linalg.norm(axis)
    align = Rotation.from_rotvec(axis * angle)
    candidates = []
    failures = []
    for yaw_deg in range(0, 360, 30):
        yaw = Rotation.from_rotvec(down * math.radians(yaw_deg))
        target = yaw * align * measured
        try:
            result = validate_path(
                initial, [(pos, target, "原位朝下")], lo, hi,
                minimum_margin_rad=MIN_MARGIN,
            )
            candidates.append((result, target))
        except RuntimeError as error:
            failures.append(str(error))
    if not candidates:
        details = failures[0] if failures else "没有可行的朝下姿态"
        raise RuntimeError(f"所有候选朝向均未通过整路径 IK 预检；未下发运动。{details}")
    result, target = max(
        candidates,
        key=lambda item: item[0]["minimum_joint_limit_margin_deg"],
    )
    points = [
        (np.asarray(point["q_rad"]), Rotation.from_quat(point["quaternion_xyzw"]))
        for point in result["joint_path"]
    ]
    print(
        f"朝下路径预检通过，预计最小关节余量 "
        f"{result['minimum_joint_limit_margin_deg']:.1f}°，"
        f"检查 {len(points)} 个连续关节点",
        flush=True,
    )
    return points


def run(robot, job, execute):
    rotation = Rotation.from_euler("xyz", vector(job, "base_to_world_rpy_rad"))
    down = rotation.inv().apply([0, 0, -1])
    force_limit = positive(job, "max_force_delta_n")
    moment_key = "tip_down_max_moment_delta_nm"
    moment_limit = positive(job, moment_key if moment_key in job else "max_moment_delta_nm")
    info = robot.info()
    if info.serialNum != "Rizon 4-062493" or robot.getMode() != rdk.Mode.IDLE or not robot.isStopped():
        raise RuntimeError("需要左臂停稳在 IDLE")
    initial = read(robot)
    fixed, start = pose(initial.tcpPose)
    lo, hi = np.array(info.qMin), np.array(info.qMax)
    base = np.array(initial.extWrenchInBase)
    if np.any(initial.q < lo) or np.any(initial.q > hi):
        raise RuntimeError("当前关节已超出控制器硬限位，朝下转动指令未下发；需先执行控制器自动恢复")
    points = plan(initial, down, lo, hi)
    if not execute or not points:
        return

    def checked():
        state = read(robot)
        pos, rot = pose(state.tcpPose)
        if np.any(np.array(state.q) < lo) or np.any(np.array(state.q) > hi):
            raise RuntimeError("实测关节超出控制器硬限位，停止朝下转动")
        drift = np.linalg.norm(pos-fixed)
        delta = np.array(state.extWrenchInBase) - base
        if drift > MAX_DRIFT:
            raise RuntimeError(f"实测 TCP 偏移 {drift*1000:.1f} mm，超过 {MAX_DRIFT*1000:g} mm")
        force_delta = np.linalg.norm(delta[:3])
        moment_delta = np.linalg.norm(delta[3:])
        if force_delta > force_limit or moment_delta > moment_limit:
            raise RuntimeError(f"触发保护：外力变化 {force_delta:.3f} N（上限 {force_limit:g} N），"
                               f"力矩变化 {moment_delta:.4f} N·m（上限 {moment_limit:g} N·m）")
        if (np.min(np.minimum(state.q-lo, hi-state.q)) < MIN_MARGIN
                or np.any(np.abs(state.tau) >= .9*np.array(info.tauMax))):
            raise RuntimeError("实测关节接近位置或力矩限值")
        return state, rot

    try:
        checked()
        if not robot.isOperational(False):
            robot.enable()
            deadline = time.monotonic()+30
            while not robot.isOperational(False):
                checked()
                if time.monotonic() >= deadline:
                    raise TimeoutError("使能超时")
                time.sleep(.05)
        robot.setMode(rdk.Mode.NRT_JOINT_POSITION)
        state, rot = checked()
        previous = np.array(initial.q)
        if max(abs(state.q-previous)) > math.radians(.5) or (start*rot.inv()).magnitude() > math.radians(1):
            raise RuntimeError("切换模式后偏离规划起点")
        for q, expected in points:
            if robot.getMode() != rdk.Mode.NRT_JOINT_POSITION or not robot.isOperational(False):
                raise RuntimeError("已退出关节控制")
            robot.sendJointPosition(q.tolist(), [0.]*7, [0.]*7, [MAX_SPEED]*7, [2*MAX_SPEED]*7)
            deadline = time.monotonic()+10
            while True:
                state, rot = checked()
                if not robot.isOperational(False) or robot.getMode() != rdk.Mode.NRT_JOINT_POSITION:
                    raise RuntimeError("已退出关节控制")
                if (np.any(state.q < np.minimum(q, previous)-math.radians(1))
                        or np.any(state.q > np.maximum(q, previous)+math.radians(1))):
                    raise RuntimeError("实测关节偏离本段路径")
                if max(abs(state.q-q)) < math.radians(.15) and max(abs(np.array(state.dq))) < math.radians(.25):
                    if (expected*rot.inv()).magnitude() > math.radians(2):
                        raise RuntimeError("实测 TCP 朝向偏离本段目标")
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError("转动等待到位超时")
                time.sleep(.05)
            previous = q
    finally:
        robot.stop()
    state, rot = checked()
    angle = math.degrees(math.acos(np.clip(np.dot(rot.apply([0, 0, 1]), down), -1, 1)))
    if angle > 2 or not robot.isStopped():
        raise RuntimeError(f"停机后未确认到位，指尖与正下方夹角 {angle:.2f}°")
    print(f"已停稳，指尖与正下方夹角 {angle:.2f}°，TCP 位置变化 {1000*np.linalg.norm(pose(state.tcpPose)[0]-fixed):.1f} mm")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="执行转动，默认只读规划")
    args = parser.parse_args()
    with (ROOT / "pick_job.json").open() as f:
        job = json.load(f)
    robot = rdk.Robot(ROBOT_IPS["left"], "192.168.2.200")
    try:
        run(robot, job, args.execute)
    except (ValueError, RuntimeError, TimeoutError) as error:
        raise SystemExit(str(error))
    finally:
        robot.disconnect()
