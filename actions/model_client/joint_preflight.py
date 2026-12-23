"""Bounded, seed-continuous IK checks for Cartesian motion paths."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from actions.model_client.observations import tcp_offset_in_flange


MODEL = (
    Path(__file__).resolve().parents[2]
    / "flexiv_ros_ws/src/flexiv_ros/flexiv_hardware/rdk/resources/flexiv_rizon4_kinematics.urdf"
)
POSITION_TOLERANCE_M = 0.002
ORIENTATION_TOLERANCE_RAD = math.radians(1)
MAX_JOINT_STEP_RAD = math.radians(5)
SAMPLE_DISTANCE_M = 0.005
SAMPLE_ANGLE_RAD = math.radians(1)
BOUND_EPSILON_RAD = math.radians(0.02)


def pose(values):
    values = np.asarray(values, dtype=float)
    if values.shape != (7,) or not np.isfinite(values).all():
        raise ValueError("控制器位姿反馈无效")
    quaternion = values[3:]
    if abs(np.linalg.norm(quaternion) - 1) > 0.01:
        raise ValueError("控制器四元数无效")
    return values[:3], Rotation.from_quat(quaternion[[1, 2, 3, 0]] / np.linalg.norm(quaternion))


def load_chain():
    chain = []
    for node in ET.parse(MODEL).getroot().findall("joint"):
        origin = node.find("origin")
        axis = node.find("axis")
        chain.append((
            np.fromstring(origin.get("xyz"), sep=" "),
            Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")),
            None if axis is None else np.fromstring(axis.get("xyz"), sep=" "),
        ))
    if sum(axis is not None for _, _, axis in chain) != 7:
        raise ValueError("Rizon 4 URDF 未提供七个旋转关节")
    return chain


def calibrated_model(robot_states):
    tcp_position, tcp_rotation = pose(robot_states.tcpPose)
    flange_position, flange_rotation = pose(robot_states.flangePose)
    tool_position = np.asarray(tcp_offset_in_flange(robot_states), dtype=float)
    tool_rotation = flange_rotation.inv() * tcp_rotation
    model = (load_chain(), tool_position, tool_rotation)
    q = np.asarray(robot_states.q, dtype=float)
    model_position, _, _ = forward(q, model)
    position_bias = tcp_position - model_position
    return (*model, position_bias, tcp_position, tcp_rotation)


def forward(q, model):
    chain, tool_position, tool_rotation = model[:3]
    position_bias = model[3] if len(model) > 3 else np.zeros(3)
    position = np.zeros(3)
    rotation = Rotation.identity()
    origins, axes = [], []
    joint_index = 0
    for offset, fixed_rotation, axis in chain:
        position += rotation.apply(offset)
        rotation *= fixed_rotation
        if axis is not None:
            origins.append(position.copy())
            axes.append(rotation.apply(axis))
            rotation *= Rotation.from_rotvec(q[joint_index] * axis)
            joint_index += 1
    position += rotation.apply(tool_position)
    position += position_bias
    rotation *= tool_rotation
    jacobian = np.column_stack((np.cross(axes, position - origins), axes)).T
    return position, rotation, jacobian


def interpolate(start_position, start_rotation, target_position, target_rotation):
    delta_rotation = target_rotation * start_rotation.inv()
    count = max(
        1,
        math.ceil(np.linalg.norm(target_position - start_position) / SAMPLE_DISTANCE_M),
        math.ceil(delta_rotation.magnitude() / SAMPLE_ANGLE_RAD),
    )
    delta_vector = delta_rotation.as_rotvec()
    for index in range(1, count + 1):
        fraction = index / count
        yield (
            start_position + fraction * (target_position - start_position),
            Rotation.from_rotvec(fraction * delta_vector) * start_rotation,
        )


def solve(target_position, target_rotation, seed, lower, upper, model):
    bounds_lower = lower + BOUND_EPSILON_RAD
    bounds_upper = upper - BOUND_EPSILON_RAD
    seed = np.clip(seed, bounds_lower, bounds_upper)

    def residual(q):
        position, rotation, _ = forward(q, model)
        rotation_error = (target_rotation * rotation.inv()).as_rotvec()
        return np.r_[(position - target_position), 0.1 * rotation_error,
                     0.002 * (q - seed)]

    result = least_squares(
        residual, seed, bounds=(bounds_lower, bounds_upper),
        xtol=1e-9, ftol=1e-9, gtol=1e-9, max_nfev=100,
    )
    position, rotation, _ = forward(result.x, model)
    position_error = np.linalg.norm(position - target_position)
    orientation_error = (target_rotation * rotation.inv()).magnitude()
    if (not result.success or position_error > POSITION_TOLERANCE_M
            or orientation_error > ORIENTATION_TOLERANCE_RAD):
        raise RuntimeError(
            f"IK 无可接受解：位置误差 {position_error*1000:.2f} mm，"
            f"姿态误差 {math.degrees(orientation_error):.2f}°"
        )
    step = np.max(np.abs(result.x - seed))
    if step > MAX_JOINT_STEP_RAD:
        raise RuntimeError(
            f"IK 关节解跳变 {math.degrees(step):.2f}°，"
            f"超过 {math.degrees(MAX_JOINT_STEP_RAD):.1f}° 单步阈值"
        )
    return result.x


def validate_path(robot_states, goals, lower, upper, minimum_margin_rad=0.0):
    q = np.asarray(robot_states.q, dtype=float)
    lower = np.asarray(lower, dtype=float)
    upper = np.asarray(upper, dtype=float)
    if q.shape != (7,) or lower.shape != (7,) or upper.shape != (7,):
        raise ValueError("IK 预检需要七轴关节位置和限位")
    if not np.isfinite(q).all() or not np.isfinite(lower).all() or not np.isfinite(upper).all():
        raise ValueError("关节位置或控制器限位无效")
    if np.any(lower >= upper) or np.any(q < lower) or np.any(q > upper):
        raise RuntimeError("起始关节角已超出控制器硬限位，未下发运动")
    start_position, start_rotation = pose(robot_states.tcpPose)
    model = calibrated_model(robot_states)
    model_position, model_rotation, _ = forward(q, model)
    if (np.linalg.norm(model_position - start_position) > 0.02
            or (model_rotation * start_rotation.inv()).magnitude() > math.radians(3)):
        raise RuntimeError("URDF 正运动学与控制器实测位姿不符，拒绝进行路径预检")

    minimum_margin = np.min(np.minimum(q - lower, upper - q))
    previous_position, previous_rotation = start_position, start_rotation
    joint_path = []
    segments = []
    for target_position, target_rotation, name in goals:
        target_position = np.asarray(target_position, dtype=float)
        if target_position.shape != (3,) or not np.isfinite(target_position).all():
            raise ValueError(f"{name} 的笛卡尔位置无效")
        if not isinstance(target_rotation, Rotation):
            target_rotation = Rotation.from_quat(target_rotation)
        segment_path = []
        for sample_position, sample_rotation in interpolate(
                previous_position, previous_rotation, target_position, target_rotation):
            q = solve(sample_position, sample_rotation, q, lower, upper, model)
            margins = np.minimum(q - lower, upper - q)
            minimum_margin = min(minimum_margin, float(np.min(margins)))
            waypoint = {
                "q_rad": q.tolist(),
                "position_m": sample_position.tolist(),
                "quaternion_xyzw": sample_rotation.as_quat().tolist(),
            }
            joint_path.append(waypoint)
            segment_path.append(waypoint)
            if minimum_margin < minimum_margin_rad:
                joint = int(np.argmin(margins)) + 1
                raise RuntimeError(
                    f"{name} 路径 A{joint} 限位余量仅 {math.degrees(minimum_margin):.2f}°，"
                    f"小于要求的 {math.degrees(minimum_margin_rad):.2f}°"
                )
        segments.append({"name": name, "joint_path": segment_path})
        previous_position, previous_rotation = target_position, target_rotation
    return {
        "minimum_joint_limit_margin_deg": math.degrees(minimum_margin),
        "cartesian_segments_checked": len(goals),
        "joint_path": joint_path,
        "segments": segments,
    }
