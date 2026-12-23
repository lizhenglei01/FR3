"""在一个终端启动或复用左臂 MoveIt，然后预检或执行相对抓取。"""
import argparse
import fcntl
import json
import math
import signal
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from urllib.parse import urlparse

import rosgraph
import rospy
from flexiv_msgs.msg import PickFeedback
from actions.model_client.pick_demo import configure_force_limit, configure_joint_motion_limits


def launch_args(master):
    uri = urlparse(master.master_uri)
    if master.is_online():
        pubs, _, services = master.getSystemState()
        publishers = dict(pubs)
        service_names = dict(services)
        left = ("/left_arm/pick_feedback" in publishers or
                "/left_arm/controller_manager/list_controllers" in service_names)
        planner = "/compute_fk" in service_names
        nodes = {n for _, owners in pubs + services for n in owners}
        if left and planner:
            return []
        if left:
            if not master.hasParam("/robot_description"):
                raise RuntimeError("左臂驱动已注册，等待其加载 robot_description 后重试")
            return ["moveit_planning_execution.launch", "load_robot_description:=false"]
        if planner or any(n.startswith(("/left_arm/", "/right_arm/")) for n in nodes):
            raise RuntimeError("已有部分机械臂节点运行，但左臂反馈尚未就绪；请检查已有启动终端")
    elif not rosgraph.network.is_local_address(uri.hostname):
        raise RuntimeError(f"无法连接远程 ROS master {master.master_uri}")
    return ["moveit_control.launch"]


def stop_owned_launch(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        # roslaunch shuts its managed nodes down in dependency order.
        process.wait()


def wait_ready(master, process, expected_serial):
    deadline = time.monotonic() + 75
    detail = "等待 ROS master"
    while time.monotonic() < deadline:
        if process is not None and process.poll() is not None:
            raise RuntimeError(f"roslaunch 已退出，返回码 {process.returncode}")
        if not master.is_online():
            time.sleep(.25)
            continue
        if not rospy.core.is_initialized():
            rospy.init_node("left_pick_bringup", anonymous=True, disable_signals=True)
        detail = "等待 MoveIt 规划服务和左臂轨迹控制器"
        pubs, _, services = master.getSystemState()
        action = "/left_arm/l_position_joint_trajectory_controller/follow_joint_trajectory/status"
        if "/compute_fk" not in dict(services) or action not in dict(pubs):
            time.sleep(.25)
            continue
        try:
            msg = rospy.wait_for_message("/left_arm/pick_feedback", PickFeedback, timeout=1)
        except rospy.ROSException:
            detail = "等待左臂 pick_feedback"
            continue
        if msg.serial != expected_serial:
            raise RuntimeError(f"左臂控制柜序列号与登记不符，实际为 {msg.serial}")
        age = (rospy.Time.now()-msg.header.stamp).to_sec()
        if msg.ready and msg.stopped and len(msg.q) == 7 and 0 <= age <= .25:
            return
        detail = f"左臂 ready={msg.ready}，stopped={msg.stopped}，返回 {len(msg.q)} 个关节角"
        time.sleep(.25)
    raise RuntimeError(f"启动等待超时，{detail}；请查看驱动输出与控制柜状态")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--plan-only", action="store_true", help="实时预检（默认）")
    mode.add_argument("--execute", action="store_true", help="预检通过后实际运动")
    target = p.add_mutually_exclusive_group()
    target.add_argument("--gripper-offset-m", nargs=3, type=float, default=[0, 0, -.2],
                        metavar=("DX", "DY", "DH"), help="默认 0 0 -0.2 米")
    target.add_argument("--home-only", action="store_true", help="仅回到保存的 Pick Home")
    p.add_argument("--max-force-delta-n", type=float, metavar="N",
                   help="本次抓取相对启动时的外力变化上限（牛顿），默认读取 pick_job.json")
    p.add_argument("--joint-speed-deg-s", type=float, metavar="DEG_S",
                   help="各关节速度上限（度/秒），默认读取任务文件，省略时为 2")
    p.add_argument("--joint-accel-deg-s2", type=float, metavar="DEG_S2",
                   help="各关节加速度上限（度/秒²），默认读取任务文件，省略时为 4")
    args = p.parse_args()
    if not all(map(math.isfinite, args.gripper_offset_m)):
        p.error("增量必须为有限数值")
    job = json.loads(Path("pick_job.json").read_text())
    if job.get("arm") != "left" or job.get("frame") != "left_base" or job.get("example_only"):
        p.error("pick_job.json 必须是左臂现场任务文件")
    if args.home_only and "q_rad" not in (job.get("pick_home") or {}):
        p.error("--home-only 需要已保存七轴角度的 Pick Home")
    force_limit = configure_force_limit(job, args.max_force_delta_n)
    speed, acceleration = configure_joint_motion_limits(job, args.joint_speed_deg_s, args.joint_accel_deg_s2)
    print(f"本次抓取外力变化上限 {force_limit:g} N", flush=True)
    serial = json.loads(Path("common/home_positions.json").read_text())["left"]["serial"]
    master = rosgraph.Master("/left_pick_bringup")
    lock_dir = Path.home() / ".cache" / "sirius-pick"
    lock_dir.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        lock = stack.enter_context((lock_dir / "left-bringup.lock").open("a"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("已有左臂单终端抓取任务正在运行") from None
        launch = launch_args(master)
        process = None
        if launch:
            print(f"启动 {launch[0]}，等待左臂和 MoveIt 就绪", flush=True)
            cmd = ["roslaunch", "-p", str(urlparse(master.master_uri).port or 11311),
                   "flexiv_moveit_config", *launch, "dual_type:=left", "use_rviz:=false"]
            process = subprocess.Popen(cmd, start_new_session=True)
            stack.callback(stop_owned_launch, process)
        else:
            print("复用已运行的左臂驱动和 MoveIt", flush=True)
        wait_ready(master, process, serial)
        args_mode = "--execute" if args.execute else "--plan-only"
        target_args = ["--home-only"] if args.home_only else ["--gripper-offset-m", *map(str, args.gripper_offset_m)]
        cmd = [sys.executable, "-m", "actions.model_client.pick_demo", "pick_job.json",
               *target_args, "--max-force-delta-n", str(force_limit),
               "--joint-speed-deg-s", str(speed), "--joint-accel-deg-s2", str(acceleration), args_mode]
        child = subprocess.Popen(cmd, start_new_session=True)
        try:
            return child.wait()
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit("已中止左臂任务")
    except (OSError, RuntimeError, ValueError) as error:
        sys.exit(f"左臂任务结束：{error}")
