"""读取 Flexiv 机械臂反馈并发送到 SIRIUS，显示模型返回的动作。"""

import argparse
import itertools
import json
import math
import socket
import time
import uuid

from actions.model_client.observations import FlexivObservationSource, ROBOT_IPS
from actions.model_client.square_alignment import SquareAlignment, compose
from actions.model_client.sirius_control import (
    DEFAULT_FORCE_LIMIT_N, DEFAULT_ROTATION_LIMIT_RAD, DEFAULT_TRANSLATION_LIMIT_M, GuardedController,
    calculate_target_eef, finite_action, require_verified_calibration,
)


def make_mock_observation():
    # One observation from the Round 1 Square simulation dataset.
    return {
        "robot0_eef_pos": [-0.110796, -0.013476, 1.007804],
        "robot0_eef_quat": [0.998480, 0.005130, 0.054500, 0.006488],
        "robot0_gripper_qpos": [0.020833, -0.020833],
        "object": [
            -0.114883, 0.197402, 0.890000,
            0.0, 0.0, 0.971105, -0.238653,
            -0.014567, -0.212480, 0.114035,
            0.233308, 0.970853, 0.019307, 0.051377,
        ],
    }


def make_observation(args, robot_source, square=None, object_state=None):
    if square is not None:
        robot_source.read()
        if object_state is None:
            with open(args.object_file, encoding="utf-8") as file:
                object_state = json.load(file)
        if getattr(args, "fixed_object", False):
            # Explicit static-pose simulation: timestamp a copied in-memory record
            # against this exact robot sample; never rewrite the input file.
            object_state = dict(object_state, timestamp=robot_source.pose_timestamp)
        return square.observation(robot_source.flange_pose(), robot_source.gripper_status,
                                  robot_source.pose_timestamp, object_state)
    if robot_source is None:
        observation = make_mock_observation()
    else:
        observation = robot_source.read()
        observation["object"] = make_mock_observation()["object"]
    if args.object_file:
        with open(args.object_file, encoding="utf-8") as file:
            object_state = json.load(file)
        if (
            not isinstance(object_state, list) or len(object_state) != 14
            or any(type(value) not in (int, float) or not math.isfinite(value)
                   for value in object_state)
        ):
            raise ValueError("object 文件必须是包含 14 个有限数值的 JSON 数组")
        observation["object"] = object_state
    return observation


def exchange(conn, stream, request, reply_type):
    conn.sendall((json.dumps(request, allow_nan=False) + "\n").encode())
    raw = stream.readline(16385)
    if not raw or len(raw) > 16384 or not raw.endswith(b"\n"):
        raise ConnectionError("服务器连接已关闭或返回了不完整的消息")
    reply = json.loads(raw)
    print(f"机器人端收到服务器数据 {reply}", flush=True)
    if isinstance(reply, dict) and reply.get("type") == "error":
        raise ValueError(f"服务器处理失败 {reply.get('message')}")
    if (
        not isinstance(reply, dict)
        or reply.get("type") != reply_type
        or reply.get("status") != "ok"
        or reply.get("episode_id") != request["episode_id"]
        or reply.get("seq") != request.get("seq")
    ):
        raise ValueError("服务器返回的消息与请求不匹配")
    return reply


class MockPolicy:
    """Deterministic policy for the offline dry run."""
    def start_episode(self, episode_id):
        self.episode_id = episode_id

    def act(self, observation, seq, timestamp):
        actions = ([0.2, -0.1, 0, 0, 0, 0, -0.25],
                   [0, 0.1, 0, 0, 0.1, 0, 0],
                   [0, 0, 0, 0, 0, 0, 0.25])
        return actions[(seq - 1) % len(actions)]


class DryRunSource:
    """Synthetic feedback used only by the default non-executing path."""
    def __init__(self):
        self._pose = ([-0.110796, -0.013476, 1.007804], [0, 0, 0, 1])
        self.gripper_status = {"feedback_valid": True, "width_m": 0.04,
                               "max_width_m": 0.08, "is_moving": False}
    def read(self):
        self.pose_timestamp = time.time()
        return {"robot0_eef_pos": self._pose[0], "robot0_eef_quat": self._pose[1],
                "robot0_gripper_qpos": [0.02, -0.02]}
    def flange_pose(self): return self._pose


class SocketPolicy:
    def __init__(self, args):
        self.args = args
        self.conn = None
        self.stream = None

    def __enter__(self):
        address = (self.args.server_ip, self.args.port)
        print(f"机器人端正在连接服务器 {address[0]}:{address[1]}", flush=True)
        self.conn = socket.create_connection(address, timeout=self.args.timeout)
        self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.stream = self.conn.makefile("rb")
        return self

    def __exit__(self, *exc):
        if self.stream:
            self.stream.close()
        if self.conn:
            self.conn.close()

    def start_episode(self, episode_id):
        self.episode_id = episode_id
        request = {"type": "start_episode", "episode_id": episode_id}
        exchange(self.conn, self.stream, request, "episode_started")

    def act(self, observation, seq, timestamp):
        request = {"type": "observation", "episode_id": self.episode_id,
                   "seq": seq, "timestamp": timestamp, "obs": observation}
        if self.robot_source is not None:
            request["gripper_state"] = self.robot_source.gripper_status.copy()
        if self.args.print_observation:
            print(f"机器人端发送观测 seq={seq} {observation}", flush=True)
            if self.robot_source is not None:
                print(f"机器人端发送夹爪状态 seq={seq} {request['gripper_state']}", flush=True)
        return exchange(self.conn, self.stream, request, "action").get("action")


def _run_loop(args, source, policy, controller=None, square=None, object_provider=None):
    live = getattr(args, "live_dry_run", False)
    if controller is not None and (live or not args.execute):
        raise ValueError("只读模式禁止使用执行器")
    episode_id = uuid.uuid4().hex
    policy.robot_source = source
    policy.start_episode(episode_id)
    observations = itertools.count(1) if args.count == 0 else range(1, args.count + 1)
    for seq in observations:
        started_at = time.monotonic()
        timestamp = time.time()
        object_state = object_provider(seq) if object_provider is not None else None
        if square is not None and object_state is None:
            with open(args.object_file, encoding="utf-8") as file:
                object_state = json.load(file)
        observation = make_observation(args, source, square, object_state)
        if source is not None:
            timestamp = source.pose_timestamp
        raw_action = policy.act(observation, seq, timestamp)
        action = finite_action(raw_action, clip_for_preview=live)
        if controller is not None:
            result = controller.dispatch(action)
            if square is not None:
                if action[6] < 0:
                    square.release()
                    print("螺母解绑：收到松爪命令且执行器反馈已张开；后续抓取须重新确认", flush=True)
                elif action[6] > 0 and not square.attached:
                    bind_on_command = getattr(args, "bind_on_close_cmd", False)
                    if result.get("grasp_confirmed") or (bind_on_command and result.get("close_command_sent")):
                        nut = (observation["object"][:3], observation["object"][3:7])
                        if bind_on_command:
                            # Bind at the command frame, before any simultaneous arm motion.
                            world_from_eef = (observation["robot0_eef_pos"], observation["robot0_eef_quat"])
                        else:
                            world_from_eef = compose(compose(square.world_from_base, source.flange_pose()),
                                                     square.flange_from_eef)
                        grip = dict(source.gripper_status, grasp_confirmed=result.get("grasp_confirmed", False))
                        square.set_grasped(world_from_eef, nut, grip, bind_on_close_cmd=bind_on_command)
                        print("螺母绑定：收到合爪命令（此模式可能空夹误绑）" if bind_on_command else "螺母绑定：Grav 稳定非零标定宽度反馈已连续满足", flush=True)
                    else:
                        print(f"螺母未绑定：{result.get('grasp_reason')}", flush=True)
        else:
            if square is not None:
                base_quat = square.world_from_base[1]
                start_pose = compose(source.flange_pose(), square.flange_from_eef)
            else:
                base_quat = [0, 0, 0, 1]
                start_pose = (observation["robot0_eef_pos"], observation["robot0_eef_quat"])
            target, _ = calculate_target_eef(start_pose, action, base_quat)
            preview = {
                "mode": "live-dry-run" if live else "dry-run", "seq": seq, "action": action,
                "target_eef_base": target,
                "gripper": "open" if action[6] < 0 else "close" if action[6] > 0 else "hold",
                "hardware_writes": 0,
            }
            if live:
                preview["raw_action"] = raw_action
                preview["action_clipped"] = list(raw_action) != action
                preview["limited_target_eef_base"], _ = calculate_target_eef(
                    start_pose, action, base_quat, DEFAULT_TRANSLATION_LIMIT_M, DEFAULT_ROTATION_LIMIT_RAD)
                if getattr(args, "bind_on_close_cmd", False):
                    # Only the virtual nut follows measured feedback. Never advance
                    # the arm or the gripper state using an unexecuted prediction.
                    if action[6] < 0:
                        square.release()
                    elif action[6] > 0 and not square.attached:
                        square.set_grasped(
                            (observation["robot0_eef_pos"], observation["robot0_eef_quat"]),
                            square.world_from_nut, source.gripper_status, bind_on_close_cmd=True)
                    preview["virtual_nut_attached"] = square.attached
            print(json.dumps(preview, allow_nan=False), flush=True)
        if args.count and seq >= args.count:
            break
        time.sleep(max(0, args.interval - (time.monotonic() - started_at)))


def run(args, dependencies=None):
    """Run one shared observe->policy->convert/dispatch loop.

    Dependencies are deliberately a Python injection seam for offline tests; CLI
    execution never constructs fake hardware and defaults remain read-only.
    """
    if dependencies is not None:
        _run_loop(args, dependencies["source"], dependencies["policy"],
                  dependencies.get("controller"), dependencies.get("square"),
                  dependencies.get("object_provider"))
        return
    calibration = square = None
    if args.square_calibration:
        with open(args.square_calibration, encoding="utf-8") as file:
            calibration = json.load(file)
        square = SquareAlignment(calibration, args.arm)
    live = getattr(args, "live_dry_run", False)
    if not args.execute and not live:
        _run_loop(args, DryRunSource() if square is not None else None, MockPolicy(), square=square)
        return
    if square is None or args.source != "flexiv" or not args.object_file:
        raise ValueError("实机模式需要 --source flexiv、--square-calibration 和 --object-file")
    if live:
        print("只读联调，读取实机反馈并请求模型预测，不下发机械臂或夹爪指令", flush=True)
    else:
        require_verified_calibration(calibration)
    print(f"使用 Square 标定 {args.square_calibration}，SquareNut 文件 {args.object_file}", flush=True)
    with FlexivObservationSource(
        args.arm, args.local_ip, args.state_timeout, args.robot_ip,
    ) as robot_source, SocketPolicy(args) as policy:
        if live:
            _run_loop(args, robot_source, policy, square=square)
            return
        from actions.model_client.observations import load_rdk
        calibration["bind_on_close_cmd"] = args.bind_on_close_cmd
        print(f"执行外力上限 {args.max_external_force_n:g} N", flush=True)
        controller = GuardedController(robot_source, load_rdk(), calibration,
                                       force_limit_n=args.max_external_force_n)
        _run_loop(args, robot_source, policy, controller, square)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--server-ip", default="127.0.0.1", help="SIRIUS 服务器的局域网 IP（只读联调或执行时连接）")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--count", type=int, default=10, help="发送次数，0 表示持续发送")
    parser.add_argument("--interval", type=float, default=0.05, help="目标发送间隔（秒）")
    parser.add_argument("--timeout", type=float, default=5.0, help="连接和接收超时（秒）")
    parser.add_argument("--source", choices=("flexiv", "mock"), default="flexiv",
                        help="实机模式只接受 flexiv，离线模式始终使用模拟反馈")
    parser.add_argument("--arm", choices=tuple(ROBOT_IPS), default="left", help="实机数据来源，默认左臂")
    parser.add_argument("--robot-ip", help="覆盖所选机械臂的控制柜 IP")
    parser.add_argument("--local-ip", default="192.168.2.200", help="连接机械臂的本机接口 IP")
    parser.add_argument("--state-timeout", type=float, default=5.0, help="等待实机反馈就绪的超时（秒）")
    parser.add_argument("--max-external-force-n", type=float, default=DEFAULT_FORCE_LIMIT_N, metavar="N",
                        help="实机执行时外力向量模长上限，单位 N，默认 40")
    parser.add_argument("--object-file", help="每帧读取的物体 JSON，Square 标定模式接受带时间戳的 SquareNut 世界位姿")
    parser.add_argument("--fixed-object", action="store_true",
                        help="把 object-file 视为固定初始螺母位姿，并在内存中同步到每帧观测时间")
    parser.add_argument("--bind-on-close-cmd", action="store_true", help="收到合爪命令即按当前位姿绑定跟踪物体；可能空夹误绑")
    parser.add_argument("--square-calibration", help="Round 1 Square 实机观测标定 JSON，使用时必须提供 --object-file")
    parser.add_argument("--print-observation", action="store_true", help="打印每帧发送的观测数据")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--live-dry-run", action="store_true",
                      help="读取实机反馈并连接模型，仅预览动作，需 Square 标定和物体文件")
    mode.add_argument("--execute", action="store_true", help="经安全检查执行模型动作；需 verified 标定")
    mode.add_argument("--dry-run", action="store_true", help="只打印模拟目标，不连接机械臂或服务器（默认）")
    args = parser.parse_args()
    if (
        not 1 <= args.port <= 65535 or args.count < 0
        or not math.isfinite(args.interval) or args.interval < 0
        or not math.isfinite(args.timeout) or args.timeout <= 0
        or not math.isfinite(args.state_timeout) or args.state_timeout <= 0
        or not math.isfinite(args.max_external_force_n) or args.max_external_force_n <= 0
    ):
        parser.error("请检查端口、发送次数、间隔和超时")
    if args.square_calibration and (args.source != "flexiv" or not args.object_file):
        parser.error("--square-calibration 需要 --source flexiv 和 --object-file")
    if args.bind_on_close_cmd and not args.square_calibration:
        parser.error("--bind-on-close-cmd 仅适用于 --square-calibration")
    if args.fixed_object and not args.square_calibration:
        parser.error("--fixed-object 仅适用于 --square-calibration")
    try:
        run(args)
    except (OSError, ValueError, OverflowError, RuntimeError, ImportError) as exc:
        raise SystemExit(f"机器人端通信失败 {exc}")
    except KeyboardInterrupt:
        print("\n机器人端已停止", flush=True)


if __name__ == "__main__":
    main()
