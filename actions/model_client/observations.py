"""Read Flexiv RDK 0.9 feedback in the single-arm SIRIUS observation format."""

import importlib
import math
from pathlib import Path
import sys
import time


ROBOT_IPS = {"left": "192.168.2.101", "right": "192.168.2.102"}
GRIPPER_TOLERANCE_M = 0.002


def load_rdk():
    if sys.version_info[:2] != (3, 8):
        raise RuntimeError("Flexiv RDK v0.9 需要 Python 3.8，请使用系统 python3 或 piano 环境")
    try:
        return importlib.import_module("flexivrdk")
    except ModuleNotFoundError as exc:
        if exc.name != "flexivrdk":
            raise
        library = Path(__file__).resolve().parents[2] / "vendor" / "flexiv_rdk" / "lib_py"
        sys.path.insert(0, str(library))
        return importlib.import_module("flexivrdk")


def gripper_feedback(gripper_states):
    """Describe measured opening, keeping uninitialized feedback unknown."""
    width = gripper_states.width
    max_width = gripper_states.maxWidth
    if not math.isfinite(max_width) or not 0 <= max_width <= 0.11:
        raise ValueError("Grav 夹爪最大开口反馈无效")
    width_limit = max_width + GRIPPER_TOLERANCE_M if max_width > 0 else 0.11
    if not math.isfinite(width) or not 0 <= width <= width_limit:
        raise ValueError("Grav 夹爪开口反馈无效")
    valid = max_width > 0
    if not valid:
        state = "unknown"
    elif gripper_states.isMoving:
        state = "moving"
    elif width <= GRIPPER_TOLERANCE_M:
        state = "closed"
    elif width >= max_width - GRIPPER_TOLERANCE_M:
        state = "open"
    else:
        state = "partial"
    feedback = {
        "state": state,
        "feedback_valid": valid,
        "width_m": width,
        "max_width_m": max_width,
        "is_moving": bool(gripper_states.isMoving),
    }
    # Some Grav/RDK builds expose measured finger force; older bindings do not.
    # Preserve absence as None so callers never treat a command limit as measured contact.
    force = getattr(gripper_states, "force", None)
    if force is None:
        force = getattr(gripper_states, "forceN", None)
    if force is not None:
        if type(force) not in (int, float) or not math.isfinite(force):
            raise ValueError("Grav force feedback invalid")
        # RDK uses a signed value: positive opens the fingers, negative closes them.
        feedback["force_n"] = float(force)
    else:
        feedback["force_n"] = None
    return feedback


def tcp_offset_in_flange(robot_states):
    """Express the measured flange-to-TCP translation in flange coordinates."""
    flange = list(robot_states.flangePose)
    tcp = list(robot_states.tcpPose)
    if len(flange) != 7 or not all(math.isfinite(value) for value in flange):
        raise ValueError("RDK 未提供有效的法兰位姿")
    norm = math.sqrt(sum(value * value for value in flange[3:]))
    if abs(norm - 1.0) > 0.01:
        raise ValueError("RDK 法兰四元数无效")
    w, x, y, z = [value / norm for value in flange[3:]]
    rotation = [
        [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
        [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
        [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)],
    ]
    delta = [tcp_value - flange_value for tcp_value, flange_value in zip(tcp[:3], flange[:3])]
    return [sum(axis_value * delta_value for axis_value, delta_value in zip(axis, delta))
            for axis in zip(*rotation)]


def rdk_pose_xyzw(pose_wxyz, label):
    pose = list(pose_wxyz)
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise ValueError(f"RDK 未提供有效的 7 维{label}位姿")
    norm = math.hypot(*pose[3:])
    if abs(norm - 1.0) > 0.01:
        raise ValueError(f"RDK {label}四元数无效")
    return pose[:3], [value / norm for value in pose[4:] + [pose[3]]]


def robot_observation(robot_states, gripper_states):
    """Convert base-frame TCP [xyz, wxyz] and opening width in metres."""
    position, quaternion_xyzw = rdk_pose_xyzw(robot_states.tcpPose, "TCP")
    width = gripper_feedback(gripper_states)["width_m"]
    return {
        "robot0_eef_pos": position,
        # The existing robosuite-style client uses [qx, qy, qz, qw].
        "robot0_eef_quat": quaternion_xyzw,
        # Map total opening to symmetric signed finger displacements.
        "robot0_gripper_qpos": [width / 2, -width / 2],
    }


class FlexivObservationSource:
    def __init__(self, arm, local_ip, timeout, robot_ip=None):
        self.arm = arm
        self.robot_ip = robot_ip or ROBOT_IPS[arm]
        self.local_ip = local_ip
        self.timeout = timeout
        self.robot = None
        self.gripper = None

    def __enter__(self):
        rdk = load_rdk()
        print(f"正在读取 {self.arm} 机械臂 {self.robot_ip}，本机接口 {self.local_ip}", flush=True)
        self.robot = rdk.Robot(self.robot_ip, self.local_ip)
        try:
            if not self.robot.isConnected():
                raise ConnectionError(f"无法连接 {self.arm} 机械臂 {self.robot_ip}")
            self.robot_states = rdk.RobotStates()
            self.gripper = rdk.Gripper(self.robot)
            self.gripper_states = rdk.GripperStates()
            deadline = time.monotonic() + self.timeout
            while True:
                try:
                    self.read()
                    break
                except ValueError as exc:
                    if time.monotonic() >= deadline:
                        raise RuntimeError(
                            f"等待机械臂反馈超时，{exc}；"
                            f"estopReleased={self.robot.isEstopReleased()}，"
                            f"operational={self.robot.isOperational(False)}。"
                            "请检查控制柜中的 TCP 和 Grav 夹爪状态"
                        ) from exc
                    time.sleep(0.1)
            print(
                f"机械臂原始反馈已就绪，TCP 在 {self.arm} 基座坐标系下（米），"
                "四元数顺序 xyzw",
                flush=True,
            )
            offset = tcp_offset_in_flange(self.robot_states)
            print(f"当前 TCP 相对法兰的平移（法兰坐标系，米）{offset}", flush=True)
            print(f"夹爪开合反馈 {self.gripper_status}", flush=True)
            if self.gripper_states.maxWidth == 0:
                print(
                    f"当前夹爪 maxWidth=0，RDK 返回的 width={self.gripper_states.width} m "
                    "尚不能确认实际夹爪开口",
                    flush=True,
                )
            return self
        except BaseException:
            self.close()
            raise

    def read(self):
        if not self.robot.isConnected():
            raise ConnectionError(f"{self.arm} 机械臂连接已断开")
        self.robot.getRobotStates(self.robot_states)
        self.pose_timestamp = time.time()
        self.gripper.getGripperStates(self.gripper_states)
        observation = robot_observation(self.robot_states, self.gripper_states)
        self.gripper_status = gripper_feedback(self.gripper_states)
        return observation

    def flange_pose(self):
        return rdk_pose_xyzw(self.robot_states.flangePose, "法兰")

    def close(self):
        if self.robot is not None:
            try:
                self.robot.disconnect()
            finally:
                self.gripper = None
                self.robot = None

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
