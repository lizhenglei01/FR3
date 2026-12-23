"""Plan a complete pick with MoveIt and dispatch the checked, timed trajectories."""

import math
import sys
import time
from dataclasses import replace
from threading import Condition, Event
from xml.etree import ElementTree

import actionlib
import moveit_commander
import numpy as np
import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal, JointTolerance
from flexiv_msgs.msg import GravCommand, PickFeedback
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, OrientationConstraint, PositionIKRequest, RobotTrajectory
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from actions.model_client.pick_demo import (
    PICK_START_ANGLE_TOLERANCE_DEG, Step, TCP_POSITION_TOLERANCE_M, configure_joint_motion_limits,
)


MARGIN = math.radians(10)
MAX_JUMP = math.radians(5)
HOLD_ANGLE = math.radians(2)
MODEL_START_ANGLE_TOLERANCE_DEG = 1.0
START_TOLERANCE = math.radians(0.5)
JOINT_SPEED = math.radians(2)
JOINT_ACCELERATION = math.radians(4)


def unpack_pose(values):
    values = np.asarray(values, dtype=float)
    if values.shape != (7,) or not np.isfinite(values).all() or abs(np.linalg.norm(values[3:])-1) > .01:
        raise RuntimeError("控制器位姿反馈无效")
    return values[:3], Rotation.from_quat(values[[4, 5, 6, 3]])


class PathUnavailable(RuntimeError):
    """A different roll about the downward tool axis may yield a valid path."""


def continuous_cartesian_trajectory(names, start, position, orientation, lower, upper, tcp_at, jacobian_at):
    """Follow interpolated TCP poses using the active model and controller bounds."""
    q = np.asarray(start).copy()
    start_position, start_rotation = tcp_at(q)
    travel = position-start_position
    turn = (orientation*start_rotation.inv()).as_rotvec()
    count = max(1, math.ceil(np.linalg.norm(travel)/.003), math.ceil(np.linalg.norm(turn)/math.radians(1)))
    points = [JointTrajectoryPoint(positions=q.tolist())]
    # Reserve an extra degree for spline interpolation when the start allows it.
    low = np.minimum(np.asarray(lower)+MARGIN+math.radians(1), q)
    high = np.maximum(np.asarray(upper)-MARGIN-math.radians(1), q)
    center = (np.asarray(lower)+upper)/2
    regularizer = .01*np.eye(7)
    # Scale rotation (radians) to a comparable translational error in meters.
    rotation_weight = .25
    for index in range(1, count+1):
        fraction = index/count
        target = start_position+fraction*travel
        rotation = Rotation.from_rotvec(fraction*turn)*start_rotation
        seed = q.copy()
        # A small null-space preference towards mid-range avoids pinning the wrist at its limit.
        preference = .04*np.clip(center-seed, -1, 1)
        for _ in range(12):
            actual, actual_rotation = tcp_at(q)
            error = np.r_[target-actual, rotation_weight*(rotation*actual_rotation.inv()).as_rotvec()]
            if np.linalg.norm(error) < .00008:
                break
            jacobian = np.asarray(jacobian_at(q)).copy()
            jacobian[3:] *= rotation_weight
            correction = lsq_linear(np.vstack((jacobian, regularizer)),
                                    np.r_[error, regularizer @ (seed-q+preference)],
                                    bounds=(np.maximum(low-q, -.035), np.minimum(high-q, .035)),
                                    method="bvls")
            if not correction.success:
                raise PathUnavailable("连续笛卡尔路径的关节修正失败")
            q = np.clip(q+correction.x, low, high)
        actual, actual_rotation = tcp_at(q)
        if (np.linalg.norm(target-actual) > .00075
                or (rotation*actual_rotation.inv()).magnitude() > math.radians(.2)
                or np.max(np.abs(q-seed)) > MAX_JUMP):
            raise PathUnavailable(f"连续笛卡尔路径在路点 {index}/{count} 无可用关节解")
        points.append(JointTrajectoryPoint(positions=q.tolist()))
    return RobotTrajectory(joint_trajectory=JointTrajectory(joint_names=names, points=points))


def reverse_trajectory(forward):
    """Reverse the controller spline exactly, including its endpoint derivatives."""
    duration = forward.points[-1].time_from_start
    reverse = JointTrajectory(joint_names=list(forward.joint_names))
    for point in reversed(forward.points):
        reverse.points.append(JointTrajectoryPoint(
            positions=list(point.positions), velocities=[-v for v in point.velocities],
            accelerations=list(point.accelerations), time_from_start=duration-point.time_from_start))
    return reverse


class MarginEntry:
    """A one-way trajectory from a valid joint position into the pick margin."""
    def __init__(self, initial):
        self.start = np.array(initial.q)
        self.lower = np.array(initial.q_min)
        self.upper = np.array(initial.q_max)
        self.direction = np.where(self.start-self.lower <= MARGIN+1e-10, 1,
                                  np.where(self.upper-self.start <= MARGIN+1e-10, -1, 0))
        self.target = self.start.copy()
        # End well inside the ordinary guard so the wrist can then align.
        self.target[self.direction == 1] = self.lower[self.direction == 1] + 2*MARGIN
        self.target[self.direction == -1] = self.upper[self.direction == -1] - 2*MARGIN
        check_margin(self.target, self.lower, self.upper)
        self.best_progress = np.zeros(7)

    @classmethod
    def from_feedback(cls, msg):
        margins = np.minimum(np.asarray(msg.q)-msg.q_min, np.asarray(msg.q_max)-msg.q)
        if np.any(margins <= math.radians(1)):
            idx = int(np.argmin(margins))
            raise RuntimeError(f"A{idx+1} 距硬限位 {math.degrees(margins[idx]):.2f}°，"
                               "自动准备需要大于轨迹控制器的 1° 跟踪容差")
        return cls(msg) if min(margins) <= MARGIN+1e-10 else None

    def monitor(self, q):
        q = np.array(q)
        active = self.direction != 0
        margin = np.minimum(q-self.lower, self.upper-q)
        if np.any(margin <= math.radians(1)) or np.any(margin[~active] <= MARGIN):
            raise RuntimeError("限位准备阶段实测关节离开允许范围")
        progress = self.direction*(q-self.start)
        if (np.any(progress < self.best_progress-math.radians(.1))
                or np.any(abs(q[~active]-self.start[~active]) > START_TOLERANCE)):
            raise RuntimeError("限位准备阶段实测关节偏离向内轨迹")
        self.best_progress = np.maximum(self.best_progress, progress)

    def trajectory(self, names):
        # Piecewise monotone quintics, at rest at both ends of each segment.
        # Zero endpoint derivatives keep all Bernstein coefficients inside the
        # interval. Other axes remain fixed throughout the entry.
        distance = max(abs(self.target-self.start))
        count = max(1, math.ceil(distance/MAX_JUMP))
        jt = JointTrajectory(joint_names=names)
        for i in range(count+1):
            q = self.start + (self.target-self.start)*(i/count)
            jt.points.append(JointTrajectoryPoint(
                positions=q.tolist(), velocities=[0.]*7, accelerations=[0.]*7,
                time_from_start=rospy.Duration.from_sec(float(i))))
        return jt


class MoveItExecutor:
    def __init__(self, arm):
        if not rospy.core.is_initialized():
            if not rosgraph.is_master_online():
                raise RuntimeError("无法连接 ROS master，请先启动左/右臂的 MoveIt 控制环境")
            moveit_commander.roscpp_initialize(sys.argv[:1])
            rospy.init_node("sirius_pick", anonymous=True, disable_signals=True)
        prefix = arm[0] + "_"
        namespace = "/" + arm + "_arm"
        self.names = [f"{prefix}joint{i}" for i in range(1, 8)]
        self.finger_joint = prefix + "finger_width_joint"
        self.base = prefix + "base_link"
        self.flange = prefix + "flange"
        self.condition = Condition()
        self.latest = None
        self.sub = rospy.Subscriber(namespace + "/pick_feedback", PickFeedback, self.receive, queue_size=1)
        self.gripper = rospy.Publisher(namespace + "/grav_command_topic", GravCommand, queue_size=1)
        self.robot = moveit_commander.RobotCommander()
        self.group = moveit_commander.MoveGroupCommander(prefix + "rizon_arm", wait_for_servers=5)
        if self.group.get_active_joints() != self.names:
            raise RuntimeError("MoveIt 规划组与控制器七轴顺序不一致")
        self.group.set_pose_reference_frame(self.base)
        self.group.set_end_effector_link(self.flange)
        self.group.set_planning_pipeline_id("ompl")
        self.group.set_planner_id("RRTConnect")
        self.group.set_goal_position_tolerance(TCP_POSITION_TOLERANCE_M)
        self.group.set_goal_orientation_tolerance(math.radians(1))
        action = namespace + "/" + prefix + "position_joint_trajectory_controller/follow_joint_trajectory"
        self.action = actionlib.SimpleActionClient(action, FollowJointTrajectoryAction)
        if not self.action.wait_for_server(rospy.Duration(5)):
            raise RuntimeError(f"左/右臂轨迹控制器未就绪 {action}")
        self.owned_goal = False
        self.ik = rospy.ServiceProxy("/compute_ik", GetPositionIK, persistent=True)
        self.fk = rospy.ServiceProxy("/compute_fk", GetPositionFK, persistent=True)
        self.validity = rospy.ServiceProxy("/check_state_validity", GetStateValidity, persistent=True)

    def receive(self, msg):
        with self.condition:
            self.latest = msg
            self.received = time.monotonic()
            self.condition.notify_all()

    def feedback(self, entry=None, for_entry=False):
        with self.condition:
            if self.latest is None:
                self.condition.wait_for(lambda: self.latest is not None, timeout=2)
            msg = self.latest
            if msg is None or time.monotonic()-self.received > .25:
                raise RuntimeError("ROS 控制器反馈超时，请确认已启动本仓库构建的硬件接口")
        age = (rospy.Time.now()-msg.header.stamp).to_sec()
        if not 0 <= age <= .25:
            raise RuntimeError("控制器反馈过期")
        if not msg.ready:
            raise RuntimeError(f"左/右臂驱动反馈 ready=false，收到 {len(msg.q)} 个关节角；"
                               "请在 Flexiv Elements 核对运行模式、急停与故障状态")
        for values, size in ((msg.q, 7), (msg.dq, 7), (msg.q_min, 7), (msg.q_max, 7),
                             (msg.wrench_base, 6)):
            if len(values) != size or not all(map(math.isfinite, values)):
                raise RuntimeError("控制器反馈维度或数值无效")
        unpack_pose(msg.tcp_wxyz)
        unpack_pose(msg.flange_wxyz)
        if entry is not None:
            entry.monitor(msg.q)
        elif for_entry:
            MarginEntry.from_feedback(msg)
        else:
            check_margin(msg.q, msg.q_min, msg.q_max)
        return msg

    def command_gripper(self, mode, values):
        if self.gripper.get_num_connections() != 1:
            raise RuntimeError("指定机械臂的 Grav 指令订阅端异常")
        self.gripper.publish(GravCommand(control_mode=mode, commands=values))

    def plan_joint_goal(self, stage):
        while not rospy.is_shutdown():
            ok, trajectory, _, code = self.group.plan()
            if ok and code.val == MoveItErrorCodes.SUCCESS:
                return trajectory
            if code.val != MoveItErrorCodes.TIMED_OUT:
                raise PathUnavailable(f"{stage} OMPL 规划失败，错误码 {code.val}")
            rospy.logwarn_throttle(10, f"{stage} 单轮规划超时，继续规划（Ctrl+C 取消）")
        raise RuntimeError(f"{stage} 规划期间 ROS 已关闭")

    def plan(self, pick, initial, entry=None):
        speed, acceleration = configure_joint_motion_limits(pick.data)
        joint_speed, joint_acceleration = math.radians(speed), math.radians(acceleration)
        velocity_scaling = min(1., .05*joint_speed/JOINT_SPEED)
        acceleration_scaling = min(1., .05*joint_acceleration/JOINT_ACCELERATION)
        self.group.set_max_velocity_scaling_factor(velocity_scaling)
        self.group.set_max_acceleration_scaling_factor(acceleration_scaling)
        state = self.robot.get_current_state()
        # MoveIt also reports passive mimic joints. Let the model derive them
        # again when the planned finger opening changes.
        model = ElementTree.fromstring(rospy.get_param("/robot_description"))
        mimic = {j.get("name") for j in model.findall("joint") if j.find("mimic") is not None}
        active = [(n, p) for n, p in zip(state.joint_state.name, state.joint_state.position)
                  if n not in mimic]
        state.joint_state.name, state.joint_state.position = zip(*active)
        indices = [state.joint_state.name.index(n) for n in self.names]
        q = np.asarray(initial.q)
        model_q = np.asarray(state.joint_state.position)[indices]
        check_start(model_q, q)
        flange_pos, flange_rot = unpack_pose(initial.flange_wxyz)
        pos, rot = unpack_pose(initial.tcp_wxyz)
        tool_position = flange_rot.inv().apply(pos-flange_pos)
        tool_rotation = flange_rot.inv()*rot
        constraints = Constraints()
        for name, low, high in zip(self.names, initial.q_min, initial.q_max):
            radius = (high - low)/2 - MARGIN
            if radius <= 0:
                raise RuntimeError(f"{name} 限位不足以保留 10° 余量")
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=(low + high)/2, tolerance_above=radius,
                tolerance_below=radius, weight=1.0))

        joint_positions = list(state.joint_state.position)
        state.joint_state.velocity = []
        state.joint_state.effort = []
        finger_index = state.joint_state.name.index(self.finger_joint)
        joint_positions[finger_index] = initial.width

        def set_state(angles):
            for i, value in zip(indices, angles):
                joint_positions[i] = value
            state.joint_state.position = tuple(joint_positions)

        def model_tcp():
            response = self.fk(Header(frame_id=self.base), [self.flange], state)
            if response.error_code.val != 1 or not response.pose_stamped:
                raise RuntimeError("MoveIt 无法计算基座系法兰位姿")
            pose = response.pose_stamped[0].pose
            xyz = pose.position
            quat = pose.orientation
            rotation = Rotation.from_quat([quat.x, quat.y, quat.z, quat.w])
            return np.array([xyz.x, xyz.y, xyz.z])+rotation.apply(tool_position), rotation*tool_rotation

        set_state(q)
        if not self.validity(state, "", Constraints()).valid:
            raise RuntimeError("MoveIt 起点与规划场景碰撞或状态无效")
        measured_pos, measured_rot = model_tcp()
        error = np.linalg.norm(measured_pos-pos)
        angle = (measured_rot.inv()*rot).magnitude()
        if error > TCP_POSITION_TOLERANCE_M or angle > math.radians(MODEL_START_ANGLE_TOLERANCE_DEG):
            raise RuntimeError(
                f"MoveIt 模型与实测起点 TCP 不符：{error*1000:.2f} mm / {math.degrees(angle):.2f}°"
                f"（允许 {TCP_POSITION_TOLERANCE_M*1000:g} mm / {MODEL_START_ANGLE_TOLERANCE_DEG:g}°）"
            )
        paths = {}
        if entry is not None:
            def check_entry_pose(angles):
                set_state(angles)
                if not self.validity(state, "", Constraints()).valid:
                    raise RuntimeError("准备限位的轨迹与场景碰撞或状态无效")
                tcp, _ = model_tcp()
                pick.check_bounds(tcp, "enter_joint_margin")
                return tcp

            jt = entry.trajectory(self.names)
            # For the inward-only portion use the measured start as its outer
            # bound. Keep the normal 10 degree guard on all other axes/sides.
            low = np.where(entry.direction == 1, q-1e-8, entry.lower+MARGIN)
            high = np.where(entry.direction == -1, q+1e-8, entry.upper-MARGIN)
            validate_timing(jt, low, high, .01, check_entry_pose, margin=0.,
                            joint_speed=joint_speed, joint_acceleration=joint_acceleration)
            q = np.array(jt.points[-1].positions)
            check_margin(q, initial.q_min, initial.q_max)
            pos, rot = model_tcp()
            paths["enter_joint_margin"] = jt
            pick.steps.insert(0, Step("enter_joint_margin", pos.tolist(),
                                      orientation_xyzw=rot.as_quat().tolist()))

        def plan_motion(step):
            position = np.asarray(step.position_m)
            orientation = Rotation.from_quat(step.orientation_xyzw or pick.orientation)
            joint_home = step.name in ("go_to_pick_home", "return_home") and pick.home_q is not None
            end_angle_limit = math.radians(PICK_START_ANGLE_TOLERANCE_DEG if step.name == "go_to_pick_home" else 2)
            rotation_delta = orientation*rot.inv()
            turn = rotation_delta.magnitude()
            travel = np.linalg.norm(position-pos)
            if joint_home:
                check_margin(pick.home_q, initial.q_min, initial.q_max)
                if (np.max(np.abs(q-pick.home_q)) <= START_TOLERANCE
                        and travel <= TCP_POSITION_TOLERANCE_M and turn <= end_angle_limit):
                    return None, q, pos, rot
            elif travel < .0001 and turn < math.radians(.1):
                return None, q, pos, rot

            def flange_goal(fraction):
                tcp_rotation = Rotation.from_rotvec(fraction*rotation_delta.as_rotvec())*rot
                flange_rotation = tcp_rotation*tool_rotation.inv()
                goal = Pose()
                xyz = pos + fraction*(position-pos) - flange_rotation.apply(tool_position)
                goal.position.x, goal.position.y, goal.position.z = xyz
                (goal.orientation.x, goal.orientation.y, goal.orientation.z,
                 goal.orientation.w) = flange_rotation.as_quat()
                return goal

            set_state(q)
            self.group.set_start_state(state)
            parallel_to_up = np.linalg.norm(np.cross(position-pos, pick.up_direction)) < .0001
            fixed_orientation = turn < math.radians(.1)
            straight = step.name in ("descend", "lift", "lower", "raise_start",
                                     "retreat", "retreat_from_pick", "orient_down", "restore_home_orientation")
            straight |= parallel_to_up and fixed_orientation and not joint_home
            oriented_return = step.name == "return_home" and joint_home and turn <= HOLD_ANGLE
            aligned_outbound = (step.name in ("approach", "descend") and pick.home_q is not None
                                and pick.tcp_cycle and turn <= HOLD_ANGLE)
            hold_orientation = fixed_orientation or oriented_return or aligned_outbound

            def validate_trajectory(trajectory, *, retime=True):
                set_state(q)
                if retime:
                    trajectory = self.group.retime_trajectory(state, trajectory, velocity_scaling, acceleration_scaling)
                jt = trajectory.joint_trajectory
                if list(jt.joint_names) != self.names or len(jt.points) < 2:
                    raise RuntimeError(f"{step.name} 时间参数化未生成有效七轴轨迹")
                check_start(jt.points[0].positions, q)

                def check_pose(angles):
                    set_state(angles)
                    if not self.validity(state, "", Constraints()).valid:
                        raise PathUnavailable(f"{step.name} 的控制器插值路径与场景碰撞或状态无效")
                    tcp, actual_rot = model_tcp()
                    angle = (actual_rot.inv()*orientation).magnitude()
                    if hold_orientation and angle > HOLD_ANGLE:
                        raise PathUnavailable(f"{step.name} 轨迹中途 TCP 姿态偏差 {math.degrees(angle):.2f}°，允许 2°")
                    if straight:
                        displacement = position-pos
                        u = np.clip(np.dot(tcp-pos, displacement)/max(travel**2, 1e-16), 0, 1)
                        if np.linalg.norm(tcp - (pos + u*displacement)) > .002:
                            raise PathUnavailable(f"{step.name} 轨迹中途偏离 TCP 直线超过 2 mm")
                    try:
                        pick.check_bounds(tcp, step.name)
                    except ValueError as error:
                        raise PathUnavailable(str(error)) from error
                    return tcp

                validate_timing(jt, initial.q_min, initial.q_max, step.speed_m_s, check_pose,
                                joint_speed=joint_speed, joint_acceleration=joint_acceleration)
                if joint_home:
                    check_start(jt.points[-1].positions, pick.home_q)
                end_pos, end_rot = model_tcp()
                if (np.linalg.norm(end_pos-position) > TCP_POSITION_TOLERANCE_M
                        or (end_rot.inv()*orientation).magnitude() > end_angle_limit):
                    raise PathUnavailable(f"{step.name} 规划终点 TCP 未对准任务位姿")
                return jt, np.asarray(jt.points[-1].positions), end_pos, end_rot

            relative_transfer = "gripper_offset_m" in pick.data and step.name in ("approach", "return_home")
            # A pick that lifts back over its target can retrace the same IK branch.
            outbound = paths.get({"retreat_from_pick": "descend", "return_home": "approach"}.get(step.name))
            if (outbound is not None and pick.home_q is not None and pick.tcp_cycle
                    and (step.name == "retreat_from_pick" or oriented_return)
                    and np.max(np.abs(q-outbound.points[-1].positions)) < 1e-8):
                try:
                    candidate = RobotTrajectory(joint_trajectory=reverse_trajectory(outbound))
                    return validate_trajectory(candidate, retime=False)
                except PathUnavailable as error:
                    rospy.loginfo("%s 逆向轨迹未通过检查：%s", step.name, error)
                    set_state(q)

            if not joint_home and (straight or hold_orientation or relative_transfer):
                count = max(1, math.ceil(turn/math.radians(2)))
                goals = [flange_goal(i/count) for i in range(1, count+1)]
                cartesian, fraction = self.group.compute_cartesian_path(
                    goals, .005, avoid_collisions=True, path_constraints=constraints)
                if fraction == 1.0:
                    try:
                        return validate_trajectory(cartesian)
                    except PathUnavailable as error:
                        if not aligned_outbound:
                            raise
                        rospy.loginfo("%s 笛卡尔轨迹未通过检查：%s", step.name, error)
                if aligned_outbound:
                    # Try a bounded, seed-continuous solution before a free-space transfer.
                    def tcp_at(angles):
                        set_state(angles)
                        return model_tcp()

                    try:
                        candidate = continuous_cartesian_trajectory(
                            self.names, q, position, orientation, initial.q_min, initial.q_max, tcp_at,
                            lambda angles: self.group.get_jacobian_matrix(angles.tolist(), tool_position.tolist()))
                        return validate_trajectory(candidate)
                    except PathUnavailable as error:
                        if straight:
                            raise
                        rospy.loginfo("%s 连续笛卡尔路径未通过检查：%s", step.name, error)
                elif straight:
                    raise PathUnavailable(f"{step.name} 直线路径仅完成 {fraction:.1%}，取消整次任务")
            set_state(q)
            self.group.set_start_state(state)
            goal = flange_goal(1.)
            if oriented_return or (hold_orientation and not joint_home):
                constraint = OrientationConstraint()
                constraint.header.frame_id = self.base
                constraint.link_name = self.flange
                constraint.orientation = goal.orientation
                constraint.weight = 1
                constraint.absolute_x_axis_tolerance = HOLD_ANGLE
                constraint.absolute_y_axis_tolerance = HOLD_ANGLE
                constraint.absolute_z_axis_tolerance = HOLD_ANGLE
                constraints.orientation_constraints = [constraint]
            try:
                self.group.set_path_constraints(constraints)
                if joint_home:
                    self.group.set_joint_value_target(pick.home_q)
                elif step.name == "return_home" and not relative_transfer:
                    self.group.set_joint_value_target(list(initial.q))
                else:
                    ik = PositionIKRequest(group_name=self.group.get_name(), robot_state=state,
                                           ik_link_name=self.flange, constraints=constraints,
                                           avoid_collisions=True, timeout=rospy.Duration(1))
                    ik.pose_stamped = PoseStamped(header=Header(frame_id=self.base), pose=goal)
                    solution = self.ik(ik)
                    if solution.error_code.val != 1:
                        raise PathUnavailable(f"{step.name} MoveIt 未找到满足限位与碰撞约束的目标关节解")
                    joints = solution.solution.joint_state
                    target = [joints.position[joints.name.index(n)] for n in self.names]
                    self.group.set_joint_value_target(target)
                trajectory = self.plan_joint_goal(step.name)
            finally:
                constraints.orientation_constraints = []
                self.group.clear_pose_targets()
                self.group.clear_path_constraints()
            return validate_trajectory(trajectory)

        for index, step in enumerate(pick.steps):
            if step.name == "enter_joint_margin":
                continue
            if step.gripper:
                # Check the modeled finger sweep at the stationary arm pose.
                end_width = initial.max_width if step.gripper == "open" else 0.
                start_width = joint_positions[finger_index]
                count = max(1, math.ceil(abs(end_width-start_width)/.005))
                for width in np.linspace(start_width, end_width, count+1):
                    joint_positions[finger_index] = width
                    set_state(q)
                    if not self.validity(state, "", Constraints()).valid:
                        raise PathUnavailable(f"{step.name} 夹爪开合路径与场景碰撞或状态无效")
                continue
            try:
                paths[step.name], q, pos, rot = plan_motion(step)
            except PathUnavailable:
                if (step.name != "return_home" or "gripper_offset_m" not in pick.data
                        or (Rotation.from_quat(step.orientation_xyzw).inv() *
                            Rotation.from_quat(pick.start_orientation)).magnitude() <= math.radians(.1)):
                    raise
                # Use the same fallback orientation for the return and the stationary release.
                step = replace(step, orientation_xyzw=pick.start_orientation)
                pick.steps[index] = step
                pick.steps[index+1] = replace(pick.steps[index+1], orientation_xyzw=step.orientation_xyzw)
                paths[step.name], q, pos, rot = plan_motion(step)
        return paths

    def execute(self, stage, trajectory, sample):
        before = sample(stage)
        check_start(before.q, trajectory.points[0].positions)
        if not before.stopped or max(map(abs, before.dq)) > math.radians(.5):
            raise RuntimeError(f"{stage} 开始前关节未停稳")
        goal = FollowJointTrajectoryGoal(trajectory=trajectory)
        goal.path_tolerance = [JointTolerance(name=n, position=math.radians(1)) for n in self.names]
        goal.goal_tolerance = [JointTolerance(name=n, position=START_TOLERANCE) for n in self.names]
        goal.goal_time_tolerance = rospy.Duration(1)
        deadline = time.monotonic()+trajectory.points[-1].time_from_start.to_sec()+3
        done = Event()
        outcome = {}

        def on_done(status, result):
            outcome.update(status=status, result=result)
            done.set()

        self.owned_goal = True
        self.action.send_goal(goal, done_cb=on_done)
        while not done.wait(.02):
            sample(stage)
            if time.monotonic() > deadline or rospy.is_shutdown():
                raise RuntimeError(f"{stage} 轨迹执行超时或 ROS 已关闭")
        result = outcome["result"]
        if outcome["status"] != GoalStatus.SUCCEEDED or result is None or result.error_code != 0:
            raise RuntimeError(f"{stage} 控制器未确认成功 {result}")
        self.owned_goal = False
        last = np.asarray(trajectory.points[-1].positions)
        settle_deadline = time.monotonic() + 1
        while True:
            measured = sample(stage)
            if measured.stopped and np.max(np.abs(np.asarray(measured.q)-last)) <= START_TOLERANCE:
                break
            if time.monotonic() >= settle_deadline:
                raise RuntimeError(f"{stage} 实测关节未在轨迹终点停稳")
            time.sleep(.02)

    def close(self):
        if self.owned_goal:
            self.action.cancel_goal()
            if not self.action.wait_for_result(rospy.Duration(1)):
                rospy.logerr("控制器未在 1 秒内确认轨迹取消，请检查机械臂状态")
        self.ik.close()
        self.fk.close()
        self.validity.close()
        self.sub.unregister()
        self.gripper.unregister()


def check_start(actual, expected):
    delta = np.abs(np.asarray(actual)-expected)
    if delta.shape != (7,) or not np.isfinite(delta).all() or max(delta) > START_TOLERANCE:
        raise RuntimeError("实测关节角偏离预检轨迹起点或终点")


def check_margin(q, lower, upper, margin=MARGIN):
    margins = np.minimum(np.asarray(q)-lower, np.asarray(upper)-q)
    if margins.shape != (7,) or not np.isfinite(margins).all():
        raise RuntimeError("关节限位或反馈无效")
    i = int(margins.argmin())
    if margins[i] <= margin + 1e-10:
        raise RuntimeError(f"A{i+1} 关节余量 {math.degrees(margins[i]):.2f}°，要求大于 {math.degrees(margin):g}°")


def validate_timing(trajectory, lower, upper, tcp_speed, check_pose, margin=MARGIN, *,
                    joint_speed=JOINT_SPEED, joint_acceleration=JOINT_ACCELERATION):
    """Bound the controller's spline, including extrema between transmitted knots."""
    times = np.array([p.time_from_start.to_sec() for p in trajectory.points])
    if (not np.isfinite(times).all() or times[0] != 0 or np.any(np.diff(times) <= 0)):
        raise RuntimeError("MoveIt 轨迹时间戳无效")
    scale = 1.
    previous_tcp = check_pose(trajectory.points[0].positions)
    for before, after, dt in zip(trajectory.points, trajectory.points[1:], np.diff(times)):
        q0, q1 = np.array(before.positions), np.array(after.positions)
        v0, v1 = np.array(before.velocities), np.array(after.velocities)
        a0, a1 = np.array(before.accelerations), np.array(after.accelerations)
        if any(v.shape != (7,) or not np.isfinite(v).all() for v in (q0,q1,v0,v1,a0,a1)):
            raise RuntimeError("MoveIt 轨迹位置、速度或加速度无效")
        if np.max(np.abs(q1-q0)) > MAX_JUMP:
            raise PathUnavailable("MoveIt 相邻七轴路点角度变化超过 5°")
        # Quintic Hermite -> Bernstein control points. The spline is inside their hull.
        hull = np.array([q0, q0+v0*dt/5, q0+2*v0*dt/5+a0*dt*dt/20,
                         q1-2*v1*dt/5+a1*dt*dt/20, q1-v1*dt/5, q1])
        for point in hull:
            check_margin(point, lower, upper, margin)
        speed_bound = np.max(np.abs(5*np.diff(hull, axis=0)/dt))
        accel_bound = np.max(np.abs(20*np.diff(hull, n=2, axis=0)/(dt*dt)))
        scale = max(scale, speed_bound/joint_speed, math.sqrt(accel_bound/joint_acceleration))
        # Sample the exact quintic used by ros_control at <= 1 degree per joint.
        count = max(1, math.ceil(speed_bound*dt/math.radians(1)))
        for index in range(1, count+1):
            u = index/count
            weights = [math.comb(5, k) * u**k * (1-u)**(5-k) for k in range(6)]
            tcp = check_pose(np.dot(weights, hull))
            scale = max(scale, np.linalg.norm(tcp-previous_tcp)*count/(tcp_speed*dt))
            previous_tcp = tcp
    for point, t in zip(trajectory.points, times):
        point.velocities = (np.asarray(point.velocities)/scale).tolist()
        point.accelerations = (np.asarray(point.accelerations)/scale**2).tolist()
        point.time_from_start = rospy.Duration.from_sec(t*scale)
