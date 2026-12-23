"""Preview or execute a fixed-orientation Flexiv pick and record feedback."""

import argparse
import copy
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from contextlib import ExitStack
from dataclasses import dataclass, replace
from types import SimpleNamespace

from actions.model_client.observations import FlexivObservationSource, ROBOT_IPS, load_rdk
from actions.model_client.observations import gripper_feedback


TCP_POSITION_TOLERANCE_M = 0.010
PICK_START_ANGLE_TOLERANCE_DEG = 3.0
START_OPEN_ANGLE_TOLERANCE_DEG = 10.0
DEFAULT_JOINT_SPEED_DEG_S = 2.0
DEFAULT_JOINT_ACCEL_DEG_S2 = 4.0


@dataclass(frozen=True)
class Step:
    name: str
    position_m: list
    gripper: str = ""
    speed_m_s: float = 0.025
    orientation_xyzw: list = None


def finite_number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} 需要有限数值")
    return value


def home_joints(values):
    if not isinstance(values, list) or len(values) != 7:
        raise ValueError("pick_home.q_rad 需要 A1 至 A7 的七个关节角（弧度）")
    return [finite_number(q, "pick_home.q_rad") for q in values]


def pose_from_json(data, name):
    if not isinstance(data, dict):
        raise ValueError(f"{name} 需要包含 position_m 和 quaternion_xyzw")
    values = []
    for key, size in (("position_m", 3), ("quaternion_xyzw", 4)):
        vector_values = data.get(key)
        if not isinstance(vector_values, list) or len(vector_values) != size:
            raise ValueError(f"{name}.{key} 需要 {size} 个数值")
        values.append([finite_number(value, f"{name}.{key}") for value in vector_values])
    position, quaternion = values
    norm = math.hypot(*quaternion)
    if abs(norm - 1.0) > 0.01:
        raise ValueError(f"{name}.quaternion_xyzw 必须接近单位四元数")
    return position, [value / norm for value in quaternion]


def unit_quaternion(data, key):
    values = data.get(key)
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError(f"{key} 需要四个数值，顺序为 xyzw")
    quaternion = [finite_number(value, key) for value in values]
    norm = math.hypot(*quaternion)
    if abs(norm - 1.0) > 0.01:
        raise ValueError(f"{key} 必须接近单位四元数")
    return [value / norm for value in quaternion]


def multiply_quaternions(left, right):
    x, y, z, w = left
    a, b, c, d = right
    return [
        w*a + x*d + y*c - z*b,
        w*b - x*c + y*d + z*a,
        w*c + x*b - y*a + z*d,
        w*d - x*a - y*b - z*c,
    ]


def conjugate(quaternion):
    x, y, z, w = quaternion
    return [-x, -y, -z, w]


def quaternion_from_rpy(roll, pitch, yaw):
    half_roll = roll / 2
    half_pitch = pitch / 2
    half_yaw = yaw / 2
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def rotate(quaternion, vector):
    return multiply_quaternions(
        multiply_quaternions(quaternion, [*vector, 0.0]), conjugate(quaternion),
    )[:3]


def vector(data, key):
    values = data.get(key)
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f"{key} 必须是包含三个数值的数组")
    return [finite_number(value, key) for value in values]


def dot(left, right):
    return sum(a * b for a, b in zip(left, right))


def offset(position, direction, distance):
    return [value + delta * distance for value, delta in zip(position, direction)]


def distance(left, right):
    return math.hypot(*(a - b for a, b in zip(left, right)))


def rotation_distance(left, right):
    return 2 * math.acos(min(1.0, abs(dot(left, right))))


def downward_orientation(orientation, up, yaw_rad=0.0):
    """Use the smallest tool rotation that points the fingertips along -up."""
    tip = rotate(orientation, [0., 0., 1.])
    down = [-v for v in up]
    cosine = min(1., max(-1., dot(tip, down)))
    if cosine >= math.cos(math.radians(2)):
        return orientation
    cross = [tip[1]*down[2] - tip[2]*down[1], tip[2]*down[0] - tip[0]*down[2],
             tip[0]*down[1] - tip[1]*down[0]]
    alignment = [*cross, 1. + cosine]
    norm = math.hypot(*alignment)
    if norm < 1e-8:
        alignment = [*rotate(orientation, [1., 0., 0.]), 0.]
    else:
        alignment = [v / norm for v in alignment]
    yaw = [*(math.sin(yaw_rad/2)*v for v in down), math.cos(yaw_rad/2)]
    return multiply_quaternions(yaw, multiply_quaternions(alignment, orientation))


def positive(data, key):
    value = finite_number(data.get(key), key)
    if value <= 0:
        raise ValueError(f"{key} 必须大于 0")
    return value


def configure_force_limit(job, override):
    if override is not None:
        job["max_force_delta_n"] = override
    return positive(job, "max_force_delta_n")


def configure_joint_motion_limits(job, speed_override=None, accel_override=None):
    for key, override, default in (
            ("joint_speed_deg_s", speed_override, DEFAULT_JOINT_SPEED_DEG_S),
            ("joint_accel_deg_s2", accel_override, DEFAULT_JOINT_ACCEL_DEG_S2)):
        if override is not None:
            job[key] = override
        job.setdefault(key, default)
    return positive(job, "joint_speed_deg_s"), positive(job, "joint_accel_deg_s2")


class PickPlan:
    def __init__(self, data, enforce_bounds=True, alignment_yaw=0., home_only=False):
        self.data = copy.deepcopy(data)
        self.arm = data.get("arm")
        self.enforce_bounds = enforce_bounds
        if self.arm not in ROBOT_IPS or data.get("frame") != f"{self.arm}_base":
            raise ValueError("arm 和 frame 必须对应同一侧实机基座，如 left 与 left_base")
        if data.get("object_frame") != "world":
            raise ValueError("object_frame 必须为 world，物体和放置点坐标按世界坐标输入")

        home = data.get("pick_home", data.get("start_tcp"))
        self.start, self.start_orientation = pose_from_json(home, "pick_home")
        self.home_q = home_joints(home["q_rad"]) if "q_rad" in home else None

        self.base_to_world_rpy = vector(data, "base_to_world_rpy_rad")
        # World and base share an origin. This rotation maps base vectors to world.
        self.base_to_world = quaternion_from_rpy(*self.base_to_world_rpy)
        world_to_base = conjugate(self.base_to_world)
        self.up_direction = rotate(world_to_base, [0, 0, 1])
        self.bounds_frame = data.get("tcp_bounds_frame", data["frame"])
        if self.bounds_frame not in ("world", data["frame"]):
            raise ValueError("tcp_bounds_frame 必须为 world 或所选机械臂的基座系")
        if enforce_bounds or data.get("tcp_min_m") is not None or data.get("tcp_max_m") is not None:
            self.lower = vector(data, "tcp_min_m")
            self.upper = vector(data, "tcp_max_m")
            if any(low >= high for low, high in zip(self.lower, self.upper)):
                raise ValueError("每个 tcp_min_m 分量都必须小于 tcp_max_m")
        self.contact_limit = positive(data, "max_force_delta_n")
        self.moment_limit = positive({"max_moment_delta_nm": data.get("max_moment_delta_nm", 3.)}, "max_moment_delta_nm")
        self.check_bounds(self.start, "pick_home")
        self.home_only = home_only
        self.top_down = False
        home_step = Step("go_to_pick_home", self.start, speed_m_s=0.010,
                         orientation_xyzw=self.start_orientation)
        if home_only:
            if self.home_q is None:
                raise ValueError("单独回位需要已保存七轴角度的 Pick Home")
            self.steps = [home_step]
            return
        relative = "gripper_offset_m" in data
        self.top_down = relative or "target_grasp_world_m" in data
        self.tcp_cycle = self.top_down or "target_tcp_world_m" in data
        if relative:
            if "target_grasp_world_m" in data or "target_tcp_world_m" in data:
                raise ValueError("夹爪增量与绝对抓取目标只能提供一项")
            dx, dy, height = vector(data, "gripper_offset_m")
            # Negative height moves toward the fingertips (TCP +Z).
            grasp_orientation = downward_orientation(self.start_orientation, self.up_direction, alignment_yaw)
            delta_base = rotate(grasp_orientation, [dx, dy, -height])
            self.object_position_base = offset(self.start, delta_base, 1)
            self.object_position_world = rotate(self.base_to_world, self.object_position_base)
        else:
            if self.top_down:
                target_key = "target_grasp_world_m"
            elif self.tcp_cycle:
                target_key = "target_tcp_world_m"
            else:
                target_key = "object_position_m"
            self.object_position_world = vector(data, target_key)
            self.object_position_base = rotate(world_to_base, self.object_position_world)

        if self.top_down or not self.tcp_cycle:
            if relative:
                self.world_down_orientation = multiply_quaternions(
                    self.base_to_world, grasp_orientation,
                )
            else:
                self.world_down_orientation = unit_quaternion(data, "world_down_orientation_xyzw")
                if dot(rotate(self.world_down_orientation, [0, 0, 1]), [0, 0, -1]) < math.cos(math.radians(2)):
                    raise ValueError("world_down_orientation_xyzw 的 TCP 局部 +Z 必须朝向世界 -Z")
            self.orientation = multiply_quaternions(world_to_base, self.world_down_orientation)
            if self.top_down:
                self.data.setdefault("tcp_to_grasp_point_m", [0.0, 0.0, 0.0])
            self.grasp_offset_tcp = vector(self.data, "tcp_to_grasp_point_m")
        if self.tcp_cycle:
            pick = self.object_position_base
            if self.top_down:
                pick = offset(pick, rotate(self.orientation, self.grasp_offset_tcp), -1)
            else:
                # Previously saved jobs with a literal TCP target use world identity.
                self.orientation = world_to_base
            above = offset(pick, self.up_direction, 0.10)
            self.steps = [
                Step("approach", above),
                Step("descend", pick, speed_m_s=0.010),
                Step("grasp", pick, "close"),
                Step("retreat_from_pick", above, speed_m_s=0.010),
                Step("return_home", self.start, orientation_xyzw=self.start_orientation),
            ]
            if relative:
                self.steps.insert(1, Step("open_above_pick", above, "open"))
                if self.home_q is None:
                    self.steps[-1] = Step("return_home", self.start, orientation_xyzw=self.orientation)
            elif self.top_down:
                self.steps.insert(0, Step("open_at_start", self.start, "open",
                                          orientation_xyzw=self.start_orientation))
        else:
            self.build_pick_steps(data, world_to_base)
        if self.tcp_cycle or "place_point_m" not in data:
            self.steps.append(replace(self.steps[-1], name="release_at_home", gripper="open"))
        if self.home_q is not None:
            self.steps.insert(0, home_step)
        for step in self.steps:
            self.check_bounds(step.position_m, step.name)

    def build_pick_steps(self, data, world_to_base):
        clearance = positive(data, "clearance_m")
        tcp_offset = rotate(self.orientation, self.grasp_offset_tcp)
        object_position = self.object_position_base.copy()
        if "grasp_offset_base_m" in data:
            object_position = offset(object_position, vector(data, "grasp_offset_base_m"), 1)
        pick = offset(object_position, tcp_offset, -1)
        place = None
        if "place_point_m" in data:
            place_world = vector(data, "place_point_m")
            place = offset(rotate(world_to_base, place_world), tcp_offset, -1)

        highest = max(
            dot(point, self.up_direction)
            for point in ([pick] if place is None else [pick, place])
        )
        transit_height = max(dot(self.start, self.up_direction), highest + clearance)

        def above(position):
            return offset(
                position, self.up_direction,
                transit_height - dot(position, self.up_direction),
            )

        pick_above = above(pick)
        start_above = above(self.start)
        self.steps = [
            Step("raise_start", start_above, speed_m_s=0.010,
                 orientation_xyzw=self.start_orientation),
            Step("orient_down", start_above, speed_m_s=0.010),
            Step("approach", pick_above),
            Step("open", pick_above, "open"),
            Step("descend", pick, speed_m_s=0.010),
            Step("grasp", pick, "close"),
            Step("lift", pick_above, speed_m_s=0.010),
        ]
        if place is not None:
            place_above = above(place)
            self.steps.extend([
                Step("transfer", place_above),
                Step("lower", place, speed_m_s=0.010),
                Step("release", place, "open"),
                Step("retreat", place_above, speed_m_s=0.010),
            ])
        home_above = above(self.start)
        self.steps.extend([
            Step("return_home_transit", home_above),
            Step("restore_home_orientation", home_above, speed_m_s=0.010,
                 orientation_xyzw=self.start_orientation),
            Step("return_home", self.start, speed_m_s=0.010,
                 orientation_xyzw=self.start_orientation),
        ])

    def check_bounds(self, position, label):
        if not self.enforce_bounds:
            return
        if self.bounds_frame == "world":
            position = rotate(self.base_to_world, position)
        for axis, low, value, high in zip("XYZ", self.lower, position, self.upper):
            if not low - 1e-12 <= value <= high + 1e-12:
                raise ValueError(f"{label} 的 TCP 超出 {self.bounds_frame} 工作范围："
                                 f"{axis}={value:.6f} m，允许 [{low}, {high}] m")

    def preview(self):
        if self.home_only:
            return {"frame": self.data["frame"], "pick_home": self.data["pick_home"],
                    "steps": [vars(step) for step in self.steps]}
        orientation_info = {}
        if "gripper_offset_m" in self.data:
            orientation_info["gripper_offset_m"] = self.data["gripper_offset_m"]
        if self.top_down:
            orientation_info["target_grasp_world_m"] = self.object_position_world
            orientation_info["tcp_to_grasp_point_m"] = self.grasp_offset_tcp
        if self.top_down or not self.tcp_cycle:
            orientation_info["world_down_orientation_xyzw"] = self.world_down_orientation
        else:
            orientation_info["target_tcp_world_m"] = self.object_position_world
            orientation_info["target_tcp_world_rpy_rad"] = [0, 0, 0]
        return {
            "frame": f"{self.arm}_base",
            "object_frame": "world",
            "base_origin_world_m": [0.0, 0.0, 0.0],
            "base_to_world_rpy_rad": self.base_to_world_rpy,
            "base_to_world_quaternion_xyzw": self.base_to_world,
            "start_tcp_position_world_m": rotate(self.base_to_world, self.start),
            "object_position_world_m": self.object_position_world,
            "object_position_base_m": self.object_position_base,
            **orientation_info,
            "quaternion_xyzw": self.orientation,
            "up_direction_base": self.up_direction,
            "bounds_enforced": self.enforce_bounds,
            "tcp_bounds_frame": self.bounds_frame,
            "tcp_position_tolerance_m": TCP_POSITION_TOLERANCE_M,
            "max_force_delta_n": self.contact_limit,
            "steps": [vars(step) for step in self.steps],
        }


def tcp_pose(msg):
    p, q = msg.tcp_wxyz[:3], msg.tcp_wxyz[3:]
    return pose_from_json({"position_m": list(p), "quaternion_xyzw": [*q[1:], q[0]]}, "TCP")


def settled(msg):
    return msg.stopped and max(map(abs, msg.dq)) <= math.radians(.5)


class PickExecution:
    def __init__(self, plan, executor, initial, write):
        self.plan = plan
        self.executor = executor
        self.initial = initial
        self.write = write
        self.margin_entry = None
        if plan.home_q is not None or "gripper_offset_m" in plan.data:
            from actions.model_client.moveit_executor import MarginEntry
            self.margin_entry = MarginEntry.from_feedback(initial)

    def sample(self, stage):
        entry = self.margin_entry if stage in ("preflight", "verify_start", "enter_joint_margin") else None
        msg = self.executor.feedback(entry=entry)
        if (msg.serial != self.initial.serial or msg.q_min != self.initial.q_min
                or msg.q_max != self.initial.q_max):
            raise RuntimeError("控制器或关节限位已改变，需要重新规划")
        position, quat = tcp_pose(msg)
        grip = gripper_feedback(SimpleNamespace(
            width=msg.width, maxWidth=msg.max_width, isMoving=msg.gripper_moving))
        wrench = list(msg.wrench_base)
        force = distance(wrench[:3], self.initial.wrench_base[:3])
        moment = distance(wrench[3:], self.initial.wrench_base[3:])
        self.write({"event": "feedback", "stage": stage, "timestamp": msg.header.stamp.to_sec(),
                    "tcp_position_m": position, "tcp_quaternion_xyzw": quat,
                    "tcp_position_world_m": rotate(self.plan.base_to_world, position),
                    "tcp_quaternion_world_xyzw": multiply_quaternions(self.plan.base_to_world, quat),
                    "joint_position_rad": list(msg.q), "joint_velocity_rad_s": list(msg.dq),
                    "stopped": msg.stopped, "joint_limit_margin_rad": [
                        min(q-low, high-q) for q, low, high in zip(msg.q, msg.q_min, msg.q_max)],
                    "gripper": grip, "external_wrench_in_base": wrench,
                    "force_delta_n": force, "moment_delta_nm": moment})
        if not grip["feedback_valid"]:
            raise RuntimeError("Grav 夹爪状态反馈无效")
        self.plan.check_bounds(position, stage)
        exceeded = []
        if force > self.plan.contact_limit:
            exceeded.append(f"外力变化 {force:.4f} N（上限 {self.plan.contact_limit:g} N）")
        if moment > self.plan.moment_limit:
            exceeded.append(f"力矩变化 {moment:.4f} N·m（上限 {self.plan.moment_limit:g} N·m）")
        if exceeded:
            detail = "，".join(exceeded)
            if stage == "approach" and self.plan.top_down:
                down_cos = -dot(rotate(quat, [0, 0, 1]), self.plan.up_direction)
                tilt = math.degrees(math.acos(min(1., max(-1., down_cos))))
                detail += f"，指尖距世界正下方 {tilt:.2f}°"
            raise RuntimeError(f"{stage} 触发保护，{detail}")
        return msg

    def wait_for(self, stage, predicate, timeout, step=None):
        deadline = time.monotonic() + timeout
        consecutive = 0
        previous_stamp = None
        msg = None
        while time.monotonic() < deadline:
            msg = self.sample(stage)
            if msg.header.stamp != previous_stamp:
                consecutive = consecutive + 1 if predicate(msg) else 0
                if consecutive >= 3:
                    return
                previous_stamp = msg.header.stamp
            time.sleep(.03)
        detail = ""
        if step is not None and msg is not None:
            pos, quat = tcp_pose(msg)
            angle = rotation_distance(quat, step.orientation_xyzw or self.plan.orientation)
            detail = (f"，末次 TCP 距计划终点 {1000 * distance(pos, step.position_m):.2f} mm"
                      f"（允许 {1000 * TCP_POSITION_TOLERANCE_M:g} mm），姿态误差"
                      f" {math.degrees(angle):.2f}°，最大关节速度"
                      f" {math.degrees(max(map(abs, msg.dq))):.2f}°/s，stopped={msg.stopped}")
        raise RuntimeError(f"{stage} 未在 {timeout:g} 秒内收到稳定到位反馈{detail}")

    def at_step(self, msg, step):
        pos, quat = tcp_pose(msg)
        angle_limit = 2
        if step.name == "enter_joint_margin":
            from actions.model_client.moveit_executor import (
                MODEL_START_ANGLE_TOLERANCE_DEG, check_margin, check_start,
            )
            # The entry commands joint angles. Its TCP target comes from model FK.
            check_start(msg.q, self.margin_entry.target)
            check_margin(msg.q, msg.q_min, msg.q_max)
            angle_limit = MODEL_START_ANGLE_TOLERANCE_DEG
        elif step.name == "open_at_start":
            angle_limit = START_OPEN_ANGLE_TOLERANCE_DEG
        elif step.name in ("go_to_pick_home", "return_home", "release_at_home") and self.plan.home_q is not None:
            from actions.model_client.moveit_executor import check_start
            check_start(msg.q, self.plan.home_q)
            if step.name == "go_to_pick_home":
                angle_limit = PICK_START_ANGLE_TOLERANCE_DEG
        orientation = step.orientation_xyzw or self.plan.orientation
        if self.plan.top_down and step.name in ("approach", "open_above_pick"):
            if ("gripper_offset_m" in self.plan.data
                    and dot(rotate(quat, [0, 0, 1]), self.plan.up_direction) > -math.cos(math.radians(2))):
                return False
            pos = offset(pos, rotate(quat, self.plan.grasp_offset_tcp), 1)
            goal = offset(self.plan.object_position_base, self.plan.up_direction, .10)
        else:
            goal = step.position_m
        return (settled(msg) and distance(pos, goal) <= TCP_POSITION_TOLERANCE_M
                and rotation_distance(quat, orientation) <= math.radians(angle_limit))

    def gripper_step(self, step):
        msg = self.sample(step.name)
        if msg.gripper_moving or not self.at_step(msg, step):
            raise RuntimeError(f"{step.name} 前 TCP 或夹爪未在目标停稳")
        opening = step.gripper == "open"
        target = msg.max_width if opening else 0.
        if opening and msg.width >= target - .002:
            self.write({"event": "skipped", "stage": step.name, "reason": "already open"})
            return
        observed = False

        def reached(feedback):
            nonlocal observed
            if not self.at_step(feedback, step):
                raise RuntimeError(f"{step.name} 中 TCP 偏离目标")
            observed |= feedback.gripper_moving or msg.width - feedback.width > .002
            if opening:
                at_width = feedback.width >= target - .002
            else:
                at_width = observed or feedback.width <= .002
            return not feedback.gripper_moving and at_width

        self.write({"event": "command", "stage": step.name, "gripper_width_m": target,
                    "gripper_speed_m_s": .02, "gripper_force_n": 10})
        try:
            self.executor.command_gripper(0, [target, .02, 10.])
            self.wait_for(step.name, reached, 12)
        except BaseException:
            try:
                self.executor.command_gripper(2, [0., 0., 0.])
            except Exception as error:
                self.write({"event": "gripper_stop_failed", "message": str(error)})
            raise

    def plan_all(self):
        from actions.model_client.moveit_executor import PathUnavailable
        if self.plan.home_only:
            return self.executor.plan(self.plan, self.initial, self.margin_entry)
        data = self.plan.data
        delta = data.get("gripper_offset_m")
        # With only a height offset, tool yaw is free and does not move the object target.
        yaw_free = (delta is not None and delta[:2] == [0, 0]
                    and rotation_distance(self.plan.orientation, self.plan.start_orientation) > math.radians(2))
        candidates = [0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180] if yaw_free else [0]
        failures = []
        for yaw in candidates:
            plan = PickPlan(data, self.plan.enforce_bounds, math.radians(yaw))
            try:
                paths = self.executor.plan(plan, self.initial, self.margin_entry)
            except PathUnavailable as error:
                if len(candidates) == 1:
                    raise
                failures.append(f"{yaw}° {error}")
                continue
            self.plan = plan
            return paths
        raise RuntimeError("各朝下方向均未找到完整抓取路径；" + "；".join(failures))

    def run(self, plan_only, quick):
        from actions.model_client.moveit_executor import check_start
        msg = self.sample("preflight")
        check_start(msg.q, self.initial.q)
        if self.plan.home_q is None:
            start_pos, start_quat = self.plan.start, self.plan.start_orientation
        else:
            if self.plan.data["pick_home"].get("serial") != msg.serial:
                raise RuntimeError("固定 Pick Home 的设备序列号与控制器不符")
            # The checked trajectory begins at the live pose. Pick offsets still use the saved home.
            start_pos, start_quat = tcp_pose(self.initial)
            joint_error = max(abs(q-h) for q, h in zip(self.initial.q, self.plan.home_q))
            print(f"距 Pick Home：TCP {1000 * distance(start_pos, self.plan.start):.1f} mm，"
                  f"最大关节偏差 {math.degrees(joint_error):.2f}°", flush=True)
        if not settled(msg) or msg.gripper_moving:
            raise RuntimeError("开始前机械臂和夹爪需要停稳")
        if not (quick or self.plan.top_down or self.plan.home_only) and msg.width < msg.max_width - .002:
            raise RuntimeError("Pick Home 的夹爪需要完全张开")
        pos, quat = tcp_pose(msg)
        if (distance(pos, start_pos) > TCP_POSITION_TOLERANCE_M
                or rotation_distance(quat, start_quat) > math.radians(PICK_START_ANGLE_TOLERANCE_DEG)):
            raise RuntimeError(f"实测 TCP 与任务起点偏差超过 {1000 * TCP_POSITION_TOLERANCE_M:g} mm 或 3°")
        paths = self.plan_all()
        self.write({"event": "planned_task", "plan": self.plan.preview()})
        msg = self.sample("verify_start")
        check_start(msg.q, self.initial.q)
        if not settled(msg) or msg.gripper_moving or abs(msg.width-self.initial.width) > .002:
            raise RuntimeError("规划后起始状态已改变，需要重新规划")
        pos, quat = tcp_pose(msg)
        if (distance(pos, start_pos) > TCP_POSITION_TOLERANCE_M or
                rotation_distance(quat, start_quat) > math.radians(PICK_START_ANGLE_TOLERANCE_DEG)):
            raise RuntimeError("规划后 TCP 偏离起点，需要重新规划")
        for name, path in paths.items():
            if path is not None:
                self.write({"event": "checked_trajectory", "stage": name,
                            "joint_names": list(path.joint_names), "points": [
                                {"q_rad": list(p.positions), "dq_rad_s": list(p.velocities),
                                 "ddq_rad_s2": list(p.accelerations), "t_s": p.time_from_start.to_sec()}
                                for p in path.points]})
        self.write({"event": "joint_path_preflight", "mode": "MoveIt", "stages": list(paths),
                    "limit_margin_deg": 10, "plan_only": plan_only,
                    "joint_speed_deg_s": self.plan.data["joint_speed_deg_s"],
                    "joint_accel_deg_s2": self.plan.data["joint_accel_deg_s2"]})
        print("Pick Home 回位轨迹已通过预检" if self.plan.home_only else "整条抓取及回程轨迹已通过预检", flush=True)
        if plan_only:
            return
        approach = next((step for step in self.plan.steps if step.name == "approach"), None)
        expected_q = self.initial.q
        for step in self.plan.steps:
            print(f"执行 {step.name}", flush=True)
            msg = self.sample(step.name)
            check_start(msg.q, expected_q)
            if step.gripper:
                self.gripper_step(step)
            else:
                if step.name == "descend" and not self.at_step(msg, approach):
                    raise RuntimeError("下降前夹持中心或朝向未对准目标上方")
                path = paths[step.name]
                if path is not None:
                    self.write({"event": "joint_path_command", "stage": step.name,
                                "waypoints": len(path.points)})
                    self.executor.execute(step.name, path, self.sample)
                    expected_q = path.points[-1].positions
                self.wait_for(step.name, lambda m: self.at_step(m, step), 2, step=step)
            self.write({"event": "stage_complete", "stage": step.name})
            if step.name == "go_to_pick_home":
                print("已确认 Pick Home 七轴和 TCP 到位、机械臂停稳", flush=True)


def run_moveit_job(job, output, live_start, plan_only=False, quick=False, home_only=False):
    speed, acceleration = configure_joint_motion_limits(job)
    print(f"本次关节速度上限 {speed:g}°/秒，加速度上限 {acceleration:g}°/秒²", flush=True)
    try:
        from actions.model_client.moveit_executor import MoveItExecutor
    except ImportError as error:
        raise RuntimeError(f"请使用 /usr/bin/python3 并加载本仓库的 ROS 工作空间（{error}）") from error
    arm = job.get("arm")
    if arm not in ROBOT_IPS:
        raise ValueError("arm 必须是 left 或 right")
    serials = Path(__file__).resolve().parents[2] / "common/home_positions.json"
    expected_serial = json.loads(serials.read_text())[arm]["serial"]
    with ExitStack() as stack:
        if not plan_only:
            # Only one local pick process may send commands to this arm at a time.
            lock_dir = Path.home() / ".cache" / "sirius-pick"
            lock_dir.mkdir(parents=True, exist_ok=True)
            lock = stack.enter_context((lock_dir / (arm + ".lock")).open("a"))
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError(f"{arm} 已有抓取任务在执行") from None
        file = stack.enter_context(output.open("x", encoding="utf-8"))
        def write(row):
            row.setdefault("timestamp", time.time())
            file.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            file.flush()

        executor = None
        try:
            executor = MoveItExecutor(arm)
            fixed_home = "q_rad" in (job.get("pick_home") or {})
            initial = executor.feedback(for_entry=fixed_home or "gripper_offset_m" in job)
            if initial.serial != expected_serial or not settled(initial):
                raise RuntimeError("控制器序列号不匹配或机械臂未停稳")
            if live_start and not fixed_home:
                position, quat = tcp_pose(initial)
                job["pick_home"] = {"position_m": position, "quaternion_xyzw": quat}
            plan = PickPlan(job, enforce_bounds=not quick, home_only=home_only)
            write({"event": "start", "job": job, "plan": plan.preview(), "serial": initial.serial,
                   "initial_external_wrench_in_base": list(initial.wrench_base)})
            PickExecution(plan, executor, initial, write).run(plan_only, quick)
        except BaseException as error:
            write({"event": "aborted", "message": str(error)})
            raise
        finally:
            if executor is not None:
                executor.close()
        write({"event": "plan_only_completed" if plan_only else "completed"})
    print(f"记录已保存到 {output}")


def save_pick_home(job_path, job, local_ip, robot_ip):
    if job.get("example_only") is True:
        raise ValueError("示例任务不能保存实机 Pick Home，请先另存并填写现场参数")
    arm = job.get("arm")
    if arm not in ROBOT_IPS:
        raise ValueError("任务文件中的 arm 必须是 left 或 right")

    rdk = load_rdk()
    with FlexivObservationSource(arm, local_ip, 5, robot_ip) as source:
        if source.robot.isFault() or not source.robot.isEstopReleased():
            raise RuntimeError("机械臂故障或急停状态不允许记录 Pick Home")
        if source.robot.getMode() != rdk.Mode.IDLE or not source.robot.isStopped():
            raise RuntimeError("记录 Pick Home 前，机械臂需要停稳并处于 IDLE 模式")
        observation = source.read()
        gripper = source.gripper_status
        if (not gripper["feedback_valid"] or gripper["is_moving"]
                or gripper["width_m"] < gripper["max_width_m"] - 0.002):
            raise RuntimeError("记录 Pick Home 前，夹爪需要反馈有效、停稳并完全张开")
        job["pick_home"] = {
            "serial": source.robot.info().serialNum,
            "q_rad": home_joints(list(source.robot_states.q)),
            "position_m": observation["robot0_eef_pos"],
            "quaternion_xyzw": observation["robot0_eef_quat"],
        }
        job.pop("start_tcp", None)
        job.pop("up_direction_base", None)

    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=str(job_path.parent),
            prefix=f".{job_path.name}.", suffix=".tmp", delete=False,
        ) as file:
            temporary_path = Path(file.name)
            json.dump(job, file, ensure_ascii=False, indent=2, allow_nan=False)
            file.write("\n")
        os.replace(str(temporary_path), str(job_path))
    finally:
        if temporary_path is not None and temporary_path.exists():
            temporary_path.unlink()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("job", type=Path, nargs="?", help="JSON 目标及测量参数")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="在指定实机上执行")
    mode.add_argument("--plan-only", action="store_true", help="从实时反馈规划整条关节轨迹，只做预检")
    mode.add_argument("--read-tcp", choices=tuple(ROBOT_IPS), help="读取指定侧的当前 TCP 位姿")
    mode.add_argument("--save-pick-home", action="store_true",
                      help="读取当前 TCP 并保存为任务文件中的 Pick Home")
    mode.add_argument("--quick-run", action="store_true",
                      help="用当前 TCP 和简化参数执行一次抓取，回到起点后松爪")
    targets = parser.add_mutually_exclusive_group()
    targets.add_argument("--home-only", action="store_true", help="仅回到保存的 Pick Home")
    targets.add_argument("--object-position-m", nargs=3, type=float, metavar=("X", "Y", "Z"),
                         help="本次物体在 world 坐标系的位置（米）")
    targets.add_argument("--target-world-m", nargs=3, type=float, metavar=("X", "Y", "Z"),
                         help="物体夹持点的世界 XYZ（米），指尖向下抓取，返回起点后松爪")
    targets.add_argument("--gripper-offset-m", nargs=3, type=float, metavar=("DX", "DY", "DH"),
                         help="起始夹爪局部 X、Y 位移和高度增量（米），DH 为负表示朝指尖方向")
    parser.add_argument("--arm", choices=tuple(ROBOT_IPS), default="left",
                        help="--quick-run 使用的机械臂，默认 left")
    parser.add_argument("--robot-ip", help="覆盖已选侧的控制柜 IP")
    parser.add_argument("--local-ip", help="直接读取 RDK 时使用的本地 IP")
    parser.add_argument("--output", type=Path, help="实机采集的 JSONL 文件路径")
    parser.add_argument("--max-force-delta-n", type=float, metavar="N",
                        help="本次抓取相对启动时的外力变化上限（牛顿），默认读取任务文件")
    parser.add_argument("--joint-speed-deg-s", type=float, metavar="DEG_S",
                        help="各关节速度上限（度/秒），默认读取任务文件，省略时为 2")
    parser.add_argument("--joint-accel-deg-s2", type=float, metavar="DEG_S2",
                        help="各关节加速度上限（度/秒²），默认读取任务文件，省略时为 4")
    args = parser.parse_args()
    if args.max_force_delta_n is not None and (args.read_tcp or args.save_pick_home):
        parser.error("--max-force-delta-n 仅用于抓取任务")
    if (args.joint_speed_deg_s is not None or args.joint_accel_deg_s2 is not None) and (args.read_tcp or args.save_pick_home):
        parser.error("关节速度参数用于抓取和回位任务")
    online = args.execute or args.plan_only
    if (online or args.quick_run) and (args.robot_ip or args.local_ip):
        parser.error("ROS 控制器地址由 rizon_control.launch 设置；IP 参数仅用于直接读取 RDK")
    args.local_ip = args.local_ip or "192.168.2.200"
    if args.target_world_m is not None or args.gripper_offset_m is not None:
        if args.quick_run or args.read_tcp or args.save_pick_home:
            parser.error("抓取目标参数用于预览或 --execute 执行")
        if args.job is None:
            args.job = Path("pick_job.json")
            if not args.job.is_file():
                if online:
                    parser.error("请指定现场任务 JSON 或在当前目录配置 pick_job.json，以读取安装变换和 TCP 工作范围")
                args.job = Path(__file__).with_name("pick_demo.example.json")
                print("离线预览采用示例起点和工作范围", file=sys.stderr)
    if args.home_only:
        if args.quick_run or args.read_tcp or args.save_pick_home:
            parser.error("--home-only 用于回位预览、--plan-only 或 --execute")
        args.job = args.job or Path("pick_job.json")
    if args.read_tcp:
        if args.object_position_m is not None:
            parser.error("--object-position-m 用于抓取任务")
        with FlexivObservationSource(args.read_tcp, args.local_ip, 5, args.robot_ip) as source:
            obs = source.read()
            print(json.dumps(
                {"position_m": obs["robot0_eef_pos"], "quaternion_xyzw": obs["robot0_eef_quat"]},
                indent=2,
            ))
        return
    if args.job is None and not args.quick_run:
        parser.error("请指定任务 JSON，或使用 --read-tcp")
    job_path = Path(__file__).with_name("pick_demo.example.json") if args.quick_run else args.job
    job = json.loads(job_path.read_text(encoding="utf-8"))
    if not isinstance(job, dict):
        raise ValueError("任务 JSON 必须是对象")
    if args.home_only and "q_rad" not in (job.get("pick_home") or {}):
        parser.error("--home-only 需要已保存七轴角度的 Pick Home")
    if not args.save_pick_home:
        configure_force_limit(job, args.max_force_delta_n)
        configure_joint_motion_limits(job, args.joint_speed_deg_s, args.joint_accel_deg_s2)
    if args.quick_run:
        if args.object_position_m is None:
            parser.error("--quick-run 必须通过 --object-position-m 提供物体世界坐标")
        job["example_only"] = False
        job["quick_run"] = True
        job["arm"] = args.arm
        job["frame"] = f"{args.arm}_base"
        job["object_position_m"] = args.object_position_m
        job.pop("place_point_m", None)
        output = args.output or Path.cwd() / f"quick-pick-{time.time_ns()}.jsonl"
        run_moveit_job(job, output, live_start=True, quick=True)
        return
    if args.save_pick_home:
        if args.object_position_m is not None:
            parser.error("--save-pick-home 不接受物体坐标")
        save_pick_home(args.job, job, args.local_ip, args.robot_ip)
        print(f"已将当前 TCP 位姿保存为 Pick Home：{args.job}")
        return
    if args.object_position_m is not None:
        for key in ("target_grasp_world_m", "gripper_offset_m", "target_tcp_world_m"):
            job.pop(key, None)
        job["object_position_m"] = args.object_position_m
    if args.target_world_m is not None:
        job.pop("target_tcp_world_m", None)
        job.pop("gripper_offset_m", None)
        job["target_grasp_world_m"] = args.target_world_m
    if args.gripper_offset_m is not None:
        job.pop("target_grasp_world_m", None)
        job.pop("target_tcp_world_m", None)
        job["gripper_offset_m"] = args.gripper_offset_m
    top_down = "target_grasp_world_m" in job or "gripper_offset_m" in job
    live_start = top_down or "target_tcp_world_m" in job
    bounds_pending = (top_down and job.get("tcp_min_m") is None
                      and job.get("tcp_max_m") is None)
    if online and bounds_pending:
        raise ValueError(f"{args.job} 已读取；tcp_min_m 和 tcp_max_m 尚未配置。"
                         f"请填写已核验的 {job.get('tcp_bounds_frame', job.get('frame'))} 系 TCP 工作范围（米）后再执行。未连接机械臂。")
    if not online:
        plan = PickPlan(job, enforce_bounds=not bounds_pending, home_only=args.home_only)
        print(json.dumps(plan.preview(), indent=2), flush=True)
        return
    if job.get("example_only") is True:
        raise ValueError("示例坐标仅用于预览，请用现场测量值填写任务文件")
    output = args.output or args.job.with_name(f"{args.job.stem}-{time.time_ns()}.jsonl")
    run_moveit_job(job, output, live_start, plan_only=args.plan_only, home_only=args.home_only)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, RuntimeError) as error:
        raise SystemExit(f"抓取示范结束：{error}") from error
    except KeyboardInterrupt:
        raise SystemExit("已中止抓取示范")
