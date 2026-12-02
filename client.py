"""读取 Flexiv 机械臂反馈并发送到 SIRIUS，显示模型返回的动作。"""

import argparse
from contextlib import ExitStack
import itertools
import json
import math
import socket
import time
import uuid

from actions.model_client.observations import FlexivObservationSource, ROBOT_IPS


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


def make_observation(args, robot_source):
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


def run(args):
    with ExitStack() as stack:
        robot_source = None
        if args.source == "flexiv":
            robot_source = stack.enter_context(FlexivObservationSource(
                args.arm, args.local_ip, args.state_timeout, args.robot_ip,
            ))
        if args.object_file:
            print(f"object 数据从文件读取 {args.object_file}", flush=True)
        else:
            print("object 数据使用原客户端的模拟值", flush=True)
        print(f"首帧观测 {json.dumps(make_observation(args, robot_source), allow_nan=False)}", flush=True)
        send_observations(args, robot_source)


def send_observations(args, robot_source):
    address = (args.server_ip, args.port)
    print(f"机器人端正在连接服务器 {address[0]}:{address[1]}", flush=True)
    with socket.create_connection(address, timeout=args.timeout) as conn:
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"机器人端连接服务器成功 {address[0]}:{address[1]}", flush=True)
        with conn.makefile("rb") as stream:
            episode_id = uuid.uuid4().hex
            start = {"type": "start_episode", "episode_id": episode_id}
            exchange(conn, stream, start, "episode_started")
            observations = itertools.count(1) if args.count == 0 else range(1, args.count + 1)
            for seq in observations:
                started_at = time.monotonic()
                request = {
                    "type": "observation",
                    "episode_id": episode_id,
                    "seq": seq,
                    "timestamp": time.time(),
                    "obs": make_observation(args, robot_source),
                }
                if robot_source is not None:
                    request["gripper_state"] = robot_source.gripper_status.copy()
                if args.print_observation:
                    print(f"机器人端发送观测 seq={seq} {request['obs']}", flush=True)
                    if robot_source is not None:
                        print(f"机器人端发送夹爪开合状态 seq={seq} {request['gripper_state']}", flush=True)
                action = exchange(conn, stream, request, "action").get("action")
                if not isinstance(action, list) or len(action) != 7 or any(
                    type(value) not in (int, float) or not math.isfinite(value)
                    for value in action
                ):
                    raise ValueError("服务器未返回有效的 7 维动作")
                if seq != args.count:
                    time.sleep(max(0, args.interval - (time.monotonic() - started_at)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server-ip", required=True, help="SIRIUS 服务器的局域网 IP")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--count", type=int, default=10, help="发送次数，0 表示持续发送")
    parser.add_argument("--interval", type=float, default=0.05, help="目标发送间隔（秒）")
    parser.add_argument("--timeout", type=float, default=5.0, help="连接和接收超时（秒）")
    parser.add_argument("--source", choices=("flexiv", "mock"), default="flexiv",
                        help="观测来源，默认读取实机；mock 使用原模拟状态")
    parser.add_argument("--arm", choices=tuple(ROBOT_IPS), default="left", help="实机数据来源，默认左臂")
    parser.add_argument("--robot-ip", help="覆盖所选机械臂的控制柜 IP")
    parser.add_argument("--local-ip", default="192.168.2.200", help="连接机械臂的本机接口 IP")
    parser.add_argument("--state-timeout", type=float, default=5.0, help="等待实机反馈就绪的超时（秒）")
    parser.add_argument("--object-file", help="14 维 object JSON 数组，每帧重新读取；默认沿用模拟 object")
    parser.add_argument("--print-observation", action="store_true", help="打印每帧发送的观测数据")
    args = parser.parse_args()
    if (
        not 1 <= args.port <= 65535 or args.count < 0
        or not math.isfinite(args.interval) or args.interval < 0
        or not math.isfinite(args.timeout) or args.timeout <= 0
        or not math.isfinite(args.state_timeout) or args.state_timeout <= 0
    ):
        parser.error("请检查端口、发送次数、间隔和超时")
    try:
        run(args)
    except (OSError, ValueError, OverflowError, RuntimeError, ImportError) as exc:
        raise SystemExit(f"机器人端通信失败 {exc}")
    except KeyboardInterrupt:
        print("\n机器人端已停止", flush=True)


if __name__ == "__main__":
    main()
