"""Preview or execute a fixed-orientation Flexiv pick and record feedback."""

import argparse
import json
import math
from pathlib import Path
import time
from dataclasses import dataclass

from actions.model_client.observations import FlexivObservationSource, ROBOT_IPS, load_rdk
from actions.model_client.square_alignment import finite_number, pose_from_json, rotate


@dataclass(frozen=True)
class Step:
    name: str
    position_m: list
    gripper: str = ""
    speed_m_s: float = 0.025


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


def positive(data, key):
    value = finite_number(data.get(key), key)
    if value <= 0:
        raise ValueError(f"{key} 必须大于 0")
    return value


class PickPlan:
    def __init__(self, data):
        self.arm = data.get("arm")
        if self.arm not in ROBOT_IPS or data.get("frame") != f"{self.arm}_base":
            raise ValueError("arm 和 frame 必须对应同一侧实机基座，如 left 与 left_base")

        self.start, self.orientation = pose_from_json(data.get("start_tcp"), "start_tcp")
        up = vector(data, "up_direction_base")
        length = math.hypot(*up)
        if abs(length - 1) > 0.01:
            raise ValueError("up_direction_base 必须是指向桌面上方的单位向量")
        up = [value / length for value in up]
        if dot(rotate(self.orientation, [0, 0, 1]), up) > -math.cos(math.radians(15)):
            raise ValueError("起始 TCP 的 +Z 必须指向桌面，允许偏离垂直方向 15°")

        self.lower = vector(data, "tcp_min_m")
        self.upper = vector(data, "tcp_max_m")
        if any(low >= high for low, high in zip(self.lower, self.upper)):
            raise ValueError("每个 tcp_min_m 分量都必须小于 tcp_max_m")
        clearance = positive(data, "clearance_m")
        self.contact_limit = positive(data, "max_force_delta_n")
        widths = data.get("grasp_width_range_m")
        if not isinstance(widths, list) or len(widths) != 2:
            raise ValueError("grasp_width_range_m 需要最小和最大开口")
        self.grasp_width = [finite_number(width, "grasp_width_range_m") for width in widths]
        if not 0 < self.grasp_width[0] < self.grasp_width[1] <= 0.11:
            raise ValueError("抓住物体时的开口须为递增的正数，单位为米")

        tcp_offset = rotate(self.orientation, vector(data, "tcp_to_grasp_point_m"))
        object_position = vector(data, "object_position_m")
        if "grasp_offset_base_m" in data:
            object_position = offset(object_position, vector(data, "grasp_offset_base_m"), 1)
        pick = offset(object_position, tcp_offset, -1)
        place = None
        if "place_point_m" in data:
            place = offset(vector(data, "place_point_m"), tcp_offset, -1)

        highest = max(dot(point, up) for point in ([pick] if place is None else [pick, place]))
        transit_height = max(dot(self.start, up), highest + clearance)

        def above(position):
            return offset(position, up, transit_height - dot(position, up))

        pick_above = above(pick)
        self.steps = [
            Step("raise_start", above(self.start)),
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
        self.check_bounds(self.start, "start_tcp")
        for step in self.steps:
            self.check_bounds(step.position_m, step.name)

    def check_bounds(self, position, label):
        if any(not low <= value <= high
               for low, value, high in zip(self.lower, position, self.upper)):
            raise ValueError(f"{label} 的 TCP 位置超出已标定范围 {position}")

    def preview(self):
        return {
            "frame": f"{self.arm}_base",
            "quaternion_xyzw": self.orientation,
            "steps": [vars(step) for step in self.steps],
        }


class PickExecution:
    def __init__(self, plan, source, write):
        self.plan = plan
        self.source = source
        self.robot = source.robot
        self.gripper = source.gripper
        self.write = write
        self.force_baseline = None
        self.started = False
        self.holding = False
        self.gripper_command_pending = False

    def check_robot(self):
        if (not self.robot.isConnected() or self.robot.isFault()
                or not self.robot.isEstopReleased() or self.robot.isRecoveryState()):
            raise RuntimeError("机械臂连接、故障或急停状态不允许继续")

    def sample(self, stage):
        self.check_robot()
        if self.started and not self.robot.isOperational(False):
            raise RuntimeError("机械臂退出可操作状态")
        obs = self.source.read()
        position = obs["robot0_eef_pos"]
        quaternion = obs["robot0_eef_quat"]
        self.plan.check_bounds(position, f"{stage} 实测")
        gripper = self.source.gripper_status
        if not gripper["feedback_valid"]:
            raise RuntimeError("Grav 夹爪状态反馈无效")
        wrench = list(self.source.robot_states.extWrenchInBase)
        if len(wrench) != 6 or not all(math.isfinite(value) for value in wrench):
            raise RuntimeError("外力反馈无效")
        self.write({
            "event": "feedback", "stage": stage,
            "timestamp": getattr(self.source, "pose_timestamp", time.time()),
            "tcp_position_m": position, "tcp_quaternion_xyzw": quaternion,
            "gripper": gripper, "external_wrench_in_base": wrench,
        })
        if self.force_baseline is not None and distance(wrench[:3], self.force_baseline) > self.plan.contact_limit:
            raise RuntimeError(f"{stage} 实测外力变化超过设定上限")
        low, high = self.plan.grasp_width
        if self.holding and not low - 0.002 <= gripper["width_m"] <= high + 0.002:
            raise RuntimeError(f"{stage} 夹爪反馈已离开夹持开口范围")
        return position, quaternion, gripper, wrench

    def wait_for(self, step, predicate, timeout):
        deadline = time.monotonic() + timeout
        stable = 0
        while time.monotonic() < deadline:
            stable = stable + 1 if predicate(self.sample(step)) else 0
            if stable == 3:
                return
            time.sleep(0.05)
        raise TimeoutError(f"{step} 超时，未收到稳定的到位或夹持反馈")

    def move(self, step):
        position, quat, _, _ = self.sample(step.name)
        travel = distance(position, step.position_m)
        if travel <= 0.002 and rotation_distance(quat, self.plan.orientation) <= math.radians(2):
            return
        qx, qy, qz, qw = self.plan.orientation
        target = [*step.position_m, qw, qx, qy, qz]
        self.write({"event": "command", "stage": step.name, "target_tcp_wxyz": target,
                    "max_linear_speed_m_s": step.speed_m_s})
        self.robot.sendCartesianMotionForce(target, [0.0] * 6, step.speed_m_s, 0.15)
        self.wait_for(
            step.name, lambda x:
            distance(x[0], step.position_m) <= 0.002
            and rotation_distance(x[1], self.plan.orientation) <= math.radians(2),
            max(5, travel / step.speed_m_s * 2 + 5),
        )

    def run_gripper(self, step):
        position, quat, state, _ = self.sample(step.name)
        if (distance(position, step.position_m) > 0.003
                or rotation_distance(quat, self.plan.orientation) > math.radians(3)):
            raise RuntimeError(f"{step.name} 前 TCP 偏离计划位置或姿态")
        if step.gripper == "open":
            target = state["max_width_m"]
            self.holding = False

            def reached(x):
                return not x[2]["is_moving"] and x[2]["width_m"] >= target - 0.002
        else:
            target = 0.0
            low, high = self.plan.grasp_width

            def reached(x):
                grip = x[2]
                if not grip["is_moving"] and grip["width_m"] < low:
                    raise RuntimeError("夹爪已闭合到预期物体宽度以下")
                return not grip["is_moving"] and low <= grip["width_m"] <= high

        self.write({"event": "command", "stage": step.name, "gripper_width_m": target,
                    "gripper_speed_m_s": 0.02, "gripper_force_n": 10})
        self.gripper_command_pending = True
        self.gripper.move(target, 0.02, 10)
        self.wait_for(step.name, reached, 12)
        self.gripper_command_pending = False
        self.holding = step.gripper == "close"

    def run(self, rdk):
        self.check_robot()
        with (Path(__file__).resolve().parents[2] / "common/home_positions.json").open(encoding="utf-8") as file:
            expected_serial = json.load(file)[self.plan.arm]["serial"]
        if self.robot.info().serialNum != expected_serial:
            raise RuntimeError("当前控制柜的序列号与项目登记的机械臂不符")
        if self.robot.getMode() != rdk.Mode.IDLE or not self.robot.isStopped():
            raise RuntimeError("开始前机械臂需要停稳并处于 IDLE 模式")
        position, quat, state, _ = self.sample("preflight")
        if distance(position, self.plan.start) > 0.005 or rotation_distance(quat, self.plan.orientation) > math.radians(3):
            raise RuntimeError("实测 TCP 与计划起点偏差超过 5 mm 或 3°")
        if self.plan.grasp_width[1] >= state["max_width_m"] - 0.002:
            raise ValueError("抓住物体的预期开口须小于实测全开开口")

        try:
            if not self.robot.isOperational(False):
                self.robot.enable()
                deadline = time.monotonic() + 30
                while not self.robot.isOperational(False):
                    self.check_robot()
                    if time.monotonic() >= deadline:
                        raise TimeoutError("等待机械臂进入可操作状态超时")
                    time.sleep(0.1)
            self.robot.setForceControlAxis([False] * 6)
            self.robot.setMode(rdk.Mode.NRT_CARTESIAN_MOTION_FORCE)
            self.started = True
            self.force_baseline = self.sample("baseline")[3][:3]
            for step in self.plan.steps:
                print(f"执行 {step.name}", flush=True)
                if step.gripper:
                    self.run_gripper(step)
                else:
                    self.move(step)
        except BaseException:
            if self.gripper_command_pending:
                self.gripper.stop()
            raise
        finally:
            self.robot.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("job", type=Path, nargs="?", help="JSON 目标及测量参数")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="在指定实机上执行")
    mode.add_argument("--read-tcp", choices=tuple(ROBOT_IPS), help="读取指定侧的当前 TCP 作为起点")
    parser.add_argument("--object-position-m", nargs=3, type=float, metavar=("X", "Y", "Z"),
                        help="本次物体在机械臂基座坐标系的位置（米）")
    parser.add_argument("--robot-ip", help="覆盖已选侧的控制柜 IP")
    parser.add_argument("--local-ip", default="192.168.2.200")
    parser.add_argument("--output", type=Path, help="实机采集的 JSONL 文件路径")
    args = parser.parse_args()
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
    if args.job is None:
        parser.error("请指定任务 JSON，或使用 --read-tcp")
    job = json.loads(args.job.read_text(encoding="utf-8"))
    if not isinstance(job, dict):
        raise ValueError("任务 JSON 必须是对象")
    if args.object_position_m is not None:
        job["object_position_m"] = args.object_position_m
    plan = PickPlan(job)
    print(json.dumps(plan.preview(), indent=2), flush=True)
    if not args.execute:
        return
    if job.get("example_only") is True:
        raise ValueError("示例坐标仅用于预览，请用现场测量值填写任务文件")
    rdk = load_rdk()
    output = args.output or args.job.with_name(f"{args.job.stem}-{time.time_ns()}.jsonl")
    with output.open("x", encoding="utf-8") as file:
        def write(row):
            file.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            file.flush()

        write({"event": "start", "plan": plan.preview(), "job": job, "timestamp": time.time()})
        try:
            with FlexivObservationSource(plan.arm, args.local_ip, 5, args.robot_ip) as source:
                PickExecution(plan, source, write).run(rdk)
        except BaseException as error:
            write({"event": "aborted", "message": str(error), "timestamp": time.time()})
            raise
        write({"event": "completed", "timestamp": time.time()})
    print(f"动作序列已完成，实机反馈已保存到 {output}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, RuntimeError) as error:
        raise SystemExit(f"抓取示范结束：{error}") from error
    except KeyboardInterrupt:
        raise SystemExit("已中止抓取示范")
