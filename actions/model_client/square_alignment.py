"""Map Flexiv flange, Grav width and tracked SquareNut pose to Round 1 observations."""

import json
import math


def finite_number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} 需要有限数值")
    return value


def pose_from_json(data, name):
    if not isinstance(data, dict):
        raise ValueError(f"{name} 需要包含 position_m 和 quaternion_xyzw")
    vectors = []
    for key, size in (("position_m", 3), ("quaternion_xyzw", 4)):
        values = data.get(key)
        if not isinstance(values, list) or len(values) != size:
            raise ValueError(f"{name}.{key} 需要 {size} 个数值")
        vectors.append([finite_number(value, f"{name}.{key}") for value in values])
    position, quat = vectors
    norm = math.hypot(*quat)
    if abs(norm - 1.0) > 0.01:
        raise ValueError(f"{name}.quaternion_xyzw 必须接近单位四元数")
    return position, [value / norm for value in quat]


def multiply_quaternions(left, right):
    x, y, z, w = left
    a, b, c, d = right
    return [
        w*a + x*d + y*c - z*b,
        w*b - x*c + y*d + z*a,
        w*c + x*b - y*a + z*d,
        w*d - x*a - y*b - z*c,
    ]


def conjugate(quat):
    x, y, z, w = quat
    return [-x, -y, -z, w]


def rotate(quat, vector):
    return multiply_quaternions(
        multiply_quaternions(quat, [*vector, 0.0]), conjugate(quat),
    )[:3]


def compose(parent_from_local, local_from_child):
    origin, rotation = parent_from_local
    offset, orientation = local_from_child
    position = [a + b for a, b in zip(origin, rotate(rotation, offset))]
    return position, multiply_quaternions(rotation, orientation)


def inverse(pose):
    position, quat = pose
    rotation = conjugate(quat)
    return rotate(rotation, [-value for value in position]), rotation


class SquareAlignment:
    def __init__(self, data, arm):
        if not isinstance(data, dict) or data.get("arm") != arm:
            raise ValueError(f"Square 标定文件的 arm 必须与 --arm {arm} 一致")
        self.world_from_base = pose_from_json(data.get("world_from_base"), "world_from_base")
        self.flange_from_eef = pose_from_json(data.get("flange_from_eef"), "flange_from_eef")
        widths = data.get("gripper_width_m")
        if not isinstance(widths, dict):
            raise ValueError("gripper_width_m 需要包含 closed 和 open")
        self.closed_width = finite_number(widths.get("closed"), "gripper_width_m.closed")
        self.open_width = finite_number(widths.get("open"), "gripper_width_m.open")
        if not 0 <= self.closed_width < self.open_width <= 0.11:
            raise ValueError("请检查夹爪开合标定值（米）")
        self.max_skew = finite_number(data.get("object_max_skew_s", 0.05), "object_max_skew_s")
        if self.max_skew <= 0:
            raise ValueError("object_max_skew_s 必须大于 0")
        self.eef_from_nut = None
        self.attached = False
        self.world_from_nut = None

    @classmethod
    def from_file(cls, path, arm):
        with open(path, encoding="utf-8") as file:
            return cls(json.load(file), arm)

    def observation(self, base_from_flange, gripper, timestamp, square_nut):
        if not gripper["feedback_valid"]:
            raise ValueError("Grav 夹爪反馈尚未就绪，无法构造 Square 观测")
        if not isinstance(square_nut, dict) or square_nut.get("frame") != "square_world":
            raise ValueError("SquareNut 跟踪文件的 frame 必须为 square_world")
        object_time = finite_number(square_nut.get("timestamp"), "SquareNut.timestamp")
        skew = abs(timestamp - object_time)
        if skew > self.max_skew:
            raise ValueError(f"SquareNut 与机械臂观测相差 {skew:.3f} s，上限 {self.max_skew:g} s")

        observed_world_from_nut = pose_from_json(square_nut, "SquareNut")
        world_from_eef = compose(compose(self.world_from_base, base_from_flange), self.flange_from_eef)
        if self.attached:
            self.world_from_nut = compose(world_from_eef, self.eef_from_nut)
        else:
            self.world_from_nut = observed_world_from_nut
        eef_from_nut = compose(inverse(world_from_eef), self.world_from_nut)
        position, quat = world_from_eef
        # All Round 1 end-effector quaternions lie in the positive-x hemisphere.
        if quat[0] < 0:
            quat = [-value for value in quat]
        relative_position, relative_quat = eef_from_nut
        if relative_quat[3] < 0:
            relative_quat = [-value for value in relative_quat]

        ratio = (gripper["width_m"] - self.closed_width) / (self.open_width - self.closed_width)
        # Panda's two finger slide joints span [0, 0.04] and [-0.04, 0] m.
        finger_qpos = 0.04 * min(1.0, max(0.0, ratio))
        return {
            "robot0_eef_pos": position,
            "robot0_eef_quat": quat,
            "robot0_gripper_qpos": [finger_qpos, -finger_qpos],
            "object": [*self.world_from_nut[0], *self.world_from_nut[1], *relative_position, *relative_quat],
        }

    def set_grasped(self, world_from_eef, world_from_nut, gripper, bind_on_close_cmd=False):
        """Bind a confirmed grasp or an explicitly requested command-based estimate."""
        if not gripper.get("feedback_valid") or (gripper.get("is_moving") and not bind_on_close_cmd):
            raise ValueError("夹爪反馈无效，或默认反馈模式下仍在运动")
        if gripper.get("grasp_confirmed") is not True and not bind_on_close_cmd:
            raise ValueError("缺少执行器依据连续稳定反馈确认抓稳")
        if not bind_on_close_cmd and not self.closed_width < gripper.get("width_m", math.inf) < self.open_width:
            raise ValueError("夹爪实测开口不在标定夹稳范围，不能绑定螺母")
        self.eef_from_nut = compose(inverse(world_from_eef), world_from_nut)
        self.world_from_nut = world_from_nut
        self.attached = True

    def release(self):
        """Detach at the current world pose; later grasp requires a new set_grasped call."""
        self.attached = False
        self.eef_from_nut = None
