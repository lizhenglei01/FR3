#!/usr/bin/env python3
"""Plan and visualize dual-Grav vertical-down motion, then return to recorded home."""

import copy
import json
import math
import sys
import threading

import moveit_commander
import numpy as np
import rospy
from geometry_msgs.msg import Point, Pose, PoseStamped
from moveit_msgs.msg import DisplayTrajectory, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
from sensor_msgs.msg import Joy
from tf.transformations import quaternion_from_matrix, quaternion_matrix
from visualization_msgs.msg import Marker, MarkerArray


DUAL_GROUP = "dual_rizon_arm"
HOME_START_TOLERANCE = 0.005
MIN_TCP_HEIGHT = -0.45


def read_home(path):
    with open(path, encoding="utf-8") as file:
        data = json.load(file)
    result = {}
    for arm, prefix in (("left", "l_"), ("right", "r_")):
        values = data[arm]["q_rad"]
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            raise RuntimeError("home_positions.json 中每个机械臂必须包含 7 个有效关节角")
        result.update({f"{prefix}joint{index}": value
                       for index, value in enumerate(values, 1)})
    return result


def state_with_joints(base_state, values):
    state = copy.deepcopy(base_state)
    names = list(state.joint_state.name)
    positions = list(state.joint_state.position)
    for name, value in values.items():
        if name in names:
            positions[names.index(name)] = value
        else:
            names.append(name)
            positions.append(value)
    state.joint_state.name = names
    state.joint_state.position = positions
    state.joint_state.velocity = []
    state.joint_state.effort = []
    return state


def joint_map(state):
    return dict(zip(state.joint_state.name, state.joint_state.position))


class RvizStepGate:
    def __init__(self):
        self._next = threading.Event()
        self._stop = threading.Event()
        self._subscriber = rospy.Subscriber(
            "/rviz_visual_tools_gui", Joy, self._callback, queue_size=1
        )

    def _callback(self, message):
        if len(message.buttons) > 1 and message.buttons[1]:
            self._next.set()
        if len(message.buttons) > 4 and message.buttons[4]:
            self._stop.set()
            self._next.set()

    def wait(self, message):
        self._next.clear()
        rospy.loginfo("%s；请在 RViz 的 RvizVisualToolsGui 中点击 Next", message)
        while not rospy.is_shutdown() and not self._next.wait(0.1):
            pass
        if rospy.is_shutdown() or self._stop.is_set():
            raise RuntimeError("用户停止了逐步操作")


class VerticalPreview:
    def __init__(self):
        self.execute = rospy.get_param("~execute", False)
        self.step = rospy.get_param("~step", True)
        self.home = read_home(rospy.get_param("~home_file"))

        self.robot = moveit_commander.RobotCommander()
        self.group = moveit_commander.MoveGroupCommander(DUAL_GROUP)
        self.group.set_planning_time(15.0)
        self.group.set_num_planning_attempts(10)
        self.group.set_max_velocity_scaling_factor(0.1)
        self.group.set_max_acceleration_scaling_factor(0.1)
        self.frame = self.group.get_planning_frame()
        required_groups = {DUAL_GROUP, "l_rizon_arm", "r_rizon_arm"}
        if not required_groups.issubset(set(self.robot.get_group_names())):
            raise RuntimeError("MoveIt 未以 dual_mode:=unified 加载双臂规划组")
        required_links = {"l_flange", "r_flange", "l_tcp", "r_tcp"}
        if not required_links.issubset(set(self.robot.get_link_names())):
            raise RuntimeError("MoveIt 模型缺少 Flexiv Grav 的法兰或 TCP link")

        rospy.wait_for_service("/compute_fk", timeout=10.0)
        rospy.wait_for_service("/compute_ik", timeout=10.0)
        self.compute_fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)
        self.compute_ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
        self.display = rospy.Publisher(
            "/move_group/display_planned_path", DisplayTrajectory,
            queue_size=1, latch=True
        )
        self.markers = rospy.Publisher(
            "/rviz_visual_tools", MarkerArray, queue_size=1, latch=True
        )
        self.gate = RvizStepGate()

    def fk(self, state, links):
        request = GetPositionFKRequest()
        request.header.frame_id = self.frame
        request.fk_link_names = links
        request.robot_state = state
        response = self.compute_fk(request)
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"MoveIt FK 失败，错误码 {response.error_code.val}")
        return dict(zip(response.fk_link_names,
                        [item.pose for item in response.pose_stamped]))

    def ik(self, state, group, link, pose):
        request = GetPositionIKRequest()
        request.ik_request.group_name = group
        request.ik_request.robot_state = state
        request.ik_request.avoid_collisions = True
        request.ik_request.ik_link_name = link
        request.ik_request.pose_stamped = PoseStamped()
        request.ik_request.pose_stamped.header.frame_id = self.frame
        request.ik_request.pose_stamped.pose = pose
        request.ik_request.timeout = rospy.Duration(0.2)
        response = self.compute_ik(request)
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        return response.solution

    @staticmethod
    def downward_pose(home_pose, x_offset, z_offset):
        quaternion = [home_pose.orientation.x, home_pose.orientation.y,
                      home_pose.orientation.z, home_pose.orientation.w]
        rotation = quaternion_matrix(quaternion)[:3, :3]
        x_axis = np.array([rotation[0, 0], rotation[1, 0], 0.0])
        if np.linalg.norm(x_axis) < 1e-6:
            x_axis = np.array([1.0, 0.0, 0.0])
        x_axis /= np.linalg.norm(x_axis)
        z_axis = np.array([0.0, 0.0, -1.0])
        y_axis = np.cross(z_axis, x_axis)
        y_axis /= np.linalg.norm(y_axis)
        matrix = np.eye(4)
        matrix[:3, 0] = x_axis
        matrix[:3, 1] = y_axis
        matrix[:3, 2] = z_axis
        qx, qy, qz, qw = quaternion_from_matrix(matrix)

        pose = Pose()
        pose.position.x = home_pose.position.x + x_offset
        pose.position.y = home_pose.position.y
        pose.position.z = home_pose.position.z + z_offset
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def find_vertical_state(self, home_state):
        home_poses = self.fk(home_state, ["l_flange", "r_flange"])
        for z_offset in (0.0, -0.06, -0.12, -0.18, -0.23):
            for x_offset in (0.0, -0.05, -0.10, -0.15):
                left_pose = self.downward_pose(
                    home_poses["l_flange"], x_offset, z_offset
                )
                right_pose = self.downward_pose(
                    home_poses["r_flange"], x_offset, z_offset
                )
                left_state = self.ik(
                    home_state, "l_rizon_arm", "l_flange", left_pose
                )
                if left_state is None:
                    continue
                vertical_state = self.ik(
                    left_state, "r_rizon_arm", "r_flange", right_pose
                )
                if vertical_state is None:
                    continue
                tcp_poses = self.fk(vertical_state, ["l_tcp", "r_tcp"])
                valid = True
                for link, tcp in tcp_poses.items():
                    rotation = quaternion_matrix([
                        tcp.orientation.x, tcp.orientation.y,
                        tcp.orientation.z, tcp.orientation.w
                    ])
                    alignment = float(np.dot(rotation[:3, 2], [0.0, 0.0, -1.0]))
                    rospy.loginfo("%s: TCP 高度 %.4f m，向下对齐 %.6f",
                                  link, tcp.position.z, alignment)
                    valid &= alignment >= 0.99 and tcp.position.z >= MIN_TCP_HEIGHT
                if valid:
                    rospy.loginfo("候选偏移：x=%.2f m，z=%.2f m", x_offset, z_offset)
                    return vertical_state
        raise RuntimeError("搜索区域内没有满足条件的双臂竖直向下 IK 姿态")

    def plan(self, start_state, target, title):
        self.group.set_start_state(start_state)
        # This method raises on failure and returns None on success.
        self.group.set_joint_value_target(target)
        success, trajectory, _, error = self.group.plan()
        if not success or not trajectory.joint_trajectory.points:
            raise RuntimeError(f"规划失败：{title}，错误码 {error.val}")
        rospy.loginfo("%s：%d 个轨迹点", title,
                      len(trajectory.joint_trajectory.points))
        return trajectory

    def trajectory_markers(self, start_state, trajectory):
        paths = {"l_tcp": [], "r_tcp": []}
        joint_names = trajectory.joint_trajectory.joint_names
        states = [start_state]
        states.extend(
            state_with_joints(start_state, dict(zip(joint_names, point.positions)))
            for point in trajectory.joint_trajectory.points
        )
        for state in states:
            for link, pose in self.fk(state, list(paths)).items():
                paths[link].append(Point(pose.position.x, pose.position.y,
                                         pose.position.z))

        delete = Marker()
        delete.action = Marker.DELETEALL
        markers = [delete]
        colors = {"l_tcp": (0.0, 0.35, 1.0), "r_tcp": (0.0, 1.0, 0.25)}
        for marker_id, link in enumerate(("l_tcp", "r_tcp")):
            marker = Marker()
            marker.header.frame_id = self.frame
            marker.header.stamp = rospy.Time.now()
            marker.ns = "Path"
            marker.id = marker_id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.008
            marker.color.r, marker.color.g, marker.color.b = colors[link]
            marker.color.a = 1.0
            marker.points = paths[link]
            markers.append(marker)
        return MarkerArray(markers)

    def show(self, start_state, trajectory, title):
        message = DisplayTrajectory()
        message.model_id = "rizon"
        message.trajectory_start = start_state
        message.trajectory = [trajectory]
        self.display.publish(message)
        self.markers.publish(self.trajectory_markers(start_state, trajectory))
        rospy.loginfo("已在 RViz 显示：%s", title)
        rospy.sleep(0.5)

    def verify_start_at_home(self, current_state):
        current = joint_map(current_state)
        missing = [name for name in self.home if name not in current]
        if missing:
            raise RuntimeError(f"当前 RobotState 缺少关节：{missing}")
        errors = {name: abs(current[name] - target)
                  for name, target in self.home.items()}
        if max(errors.values()) > HOME_START_TOLERANCE:
            raise RuntimeError(
                "实机不在记录的 home 附近；请先运行 backhome.py both home"
            )

    def run(self):
        current_state = self.robot.get_current_state()
        if self.execute:
            self.verify_start_at_home(current_state)
        home_state = state_with_joints(current_state, self.home)
        vertical_state = self.find_vertical_state(home_state)
        vertical_target = {
            name: value for name, value in joint_map(vertical_state).items()
            if name in self.group.get_active_joints()
        }

        down_plan = self.plan(home_state, vertical_target, "双臂夹爪竖直向下")
        self.show(home_state, down_plan, "双臂夹爪竖直向下")
        if self.step:
            self.gate.wait("请检查向下轨迹")
        if self.execute:
            if not self.group.execute(down_plan, wait=True):
                raise RuntimeError("竖直向下轨迹执行失败，未开始返回 home")
            self.group.stop()
            return_start = self.robot.get_current_state()
        else:
            return_start = vertical_state

        home_plan = self.plan(return_start, self.home, "返回记录的 home")
        self.show(return_start, home_plan, "返回记录的 home")
        if self.step:
            self.gate.wait("请检查返回 home 轨迹")
        if self.execute:
            if not self.group.execute(home_plan, wait=True):
                raise RuntimeError("返回 home 轨迹执行失败")
            self.group.stop()
            rospy.loginfo("双臂已返回记录的 home；本节点不改变夹爪开口")
        else:
            rospy.loginfo("预览完成，没有向机械臂发送运动命令")


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("vertical_preview_py")
    try:
        VerticalPreview().run()
    except Exception as error:
        rospy.logerr("%s", error)
        return 1
    finally:
        moveit_commander.roscpp_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
