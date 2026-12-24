"""Validated OSC_POSE action conversion and guarded Flexiv/Grav dispatch."""
import math
import time
import threading

from actions.model_client.square_alignment import multiply_quaternions, conjugate, rotate

DEFAULT_TRANSLATION_LIMIT_M = 0.01
DEFAULT_ROTATION_LIMIT_RAD = 0.1
DEFAULT_FORCE_LIMIT_N = 40.0
ACTION_BOUND_TOLERANCE = 1e-3


def require_verified_calibration(calibration):
    if calibration.get("example_only") is not False or calibration.get("verified") is not True:
        raise RuntimeError("unverified calibration blocks hardware execution")


def finite_action(action, *, clip_for_preview=False):
    if not isinstance(action, (list, tuple)) or len(action) != 7:
        raise ValueError("Sirius action must contain 7 numbers")
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in action):
        raise ValueError("Sirius action entries must be finite numbers")
    if clip_for_preview:
        return [max(-1.0, min(1.0, x)) for x in action]
    if any(abs(x) > 1.0 + ACTION_BOUND_TOLERANCE for x in action):
        raise ValueError("Sirius action entries must be within [-1,1]")
    return [max(-1.0, min(1.0, x)) for x in action]

def world_delta_to_base(action, world_from_base_quat):
    a = finite_action(action)
    # OSC_POSE components are independent normalized world-frame dx and axis-angle.
    world_t = [v * 0.05 for v in a[:3]]
    world_r = [v * 0.5 for v in a[3:6]]
    base_from_world = conjugate(world_from_base_quat)
    return rotate(base_from_world, world_t), rotate(base_from_world, world_r), a[6]

def target_pose(base_pose_xyzw, delta, flange_from_eef):
    pos, quat = base_pose_xyzw
    dp, dr, _ = delta
    target_pos = [x+y for x, y in zip(pos, dp)]
    angle = math.hypot(*dr)
    if angle:
        axis = [x/angle for x in dr]
        dq = [*(x*math.sin(angle/2) for x in axis), math.cos(angle/2)]
        target_quat = multiply_quaternions(dq, quat)  # base-frame increment left-multiplies
    else:
        target_quat = list(quat)
    # Return the target eef/TCP pose. RDK's Cartesian command is TCP-based;
    # flange_from_eef is applied when converting measured flange feedback.
    return target_pos, target_quat


def calculate_target_eef(current_eef_base, action, world_from_base_quat,
                         max_translation_m=None, max_rotation_rad=None):
    """Shared dry-run/execute target conversion from one measured base-frame TCP pose."""
    dp, dr, grip = world_delta_to_base(action, world_from_base_quat)
    if max_translation_m is not None:
        norm = math.hypot(*dp)
        if norm > max_translation_m:
            dp = [v * max_translation_m / norm for v in dp]
    if max_rotation_rad is not None:
        norm = math.hypot(*dr)
        if norm > max_rotation_rad:
            dr = [v * max_rotation_rad / norm for v in dr]
    return target_pose(current_eef_base, (dp, dr, grip), None), (dp, dr, grip)

class GuardedController:
    def __init__(self, source, rdk, calibration, max_translation_m=DEFAULT_TRANSLATION_LIMIT_M,
                 max_rotation_rad=DEFAULT_ROTATION_LIMIT_RAD,
                 timeout_s=1.0, force_limit_n=DEFAULT_FORCE_LIMIT_N):
        from actions.model_client.square_alignment import pose_from_json
        self.source, self.robot, self.gripper, self.rdk = source, source.robot, source.gripper, rdk
        self.calibration = dict(calibration)
        self.calibration["world_from_base"] = pose_from_json(calibration.get("world_from_base"), "world_from_base")
        self.calibration["flange_from_eef"] = pose_from_json(calibration.get("flange_from_eef"), "flange_from_eef")
        self.max_translation_m, self.max_rotation_rad = max_translation_m, max_rotation_rad
        if type(force_limit_n) not in (int, float) or not math.isfinite(force_limit_n) or force_limit_n <= 0:
            raise ValueError("max external force must be a finite positive number")
        self.timeout_s, self.force_limit_n = timeout_s, force_limit_n
        self.gripper_request = None
        stable_frames = calibration.get("grasp_stable_frames", 3)
        contact_min = calibration.get("grasp_contact_force_min_n")
        if type(stable_frames) is not int or stable_frames < 2:
            raise ValueError("grasp_stable_frames must be an integer >= 2")
        if contact_min is not None and (
            type(contact_min) not in (int, float) or not math.isfinite(contact_min) or contact_min < 0
        ):
            raise ValueError("grasp_contact_force_min_n must be a finite nonnegative number")

    def _safe(self):
        r = self.robot
        if not r.isConnected() or r.isFault() or not r.isEstopReleased() or r.isRecoveryState():
            raise RuntimeError("Flexiv connection/fault/estop/recovery state blocks action")
        if not r.isOperational(False):
            raise RuntimeError("Flexiv is not operational")
        self.source.read()
        from actions.model_client.observations import rdk_pose_xyzw
        from actions.model_client.square_alignment import compose
        measured_tcp = rdk_pose_xyzw(self.source.robot_states.tcpPose, "TCP")
        predicted_tcp = compose(self.source.flange_pose(), self.calibration["flange_from_eef"])
        tcp_dot = abs(sum(a*b for a, b in zip(measured_tcp[1], predicted_tcp[1])))
        if math.dist(measured_tcp[0], predicted_tcp[0]) > 0.002 or 2*math.acos(min(1.0, tcp_dot)) > math.radians(2):
            raise RuntimeError("measured RDK TCP disagrees with calibrated flange_from_eef")
        wrench = list(self.source.robot_states.extWrenchInBase)
        if len(wrench) != 6 or any(not math.isfinite(v) for v in wrench):
            raise RuntimeError("invalid external wrench feedback")
        if math.sqrt(sum(v*v for v in wrench[:3])) > self.force_limit_n:
            raise RuntimeError("external force limit exceeded")
        if any(not math.isfinite(v) for v in self.source.robot_states.q):
            raise RuntimeError("invalid joint feedback")
        info = r.info()
        q, qmin, qmax = self.source.robot_states.q, info.qMin, info.qMax
        if len(q) != 7 or len(qmin) != 7 or len(qmax) != 7:
            raise RuntimeError("joint limit feedback unavailable")
        margin = math.radians(10)
        if any(v < lo + margin or v > hi - margin for v, lo, hi in zip(q, qmin, qmax)):
            raise RuntimeError("joint is inside 10 degree limit protection zone")
        return self.source.robot_states

    def dispatch(self, action):
        action = finite_action(action)
        # Fail closed until calibration is explicitly measured and reviewed.
        require_verified_calibration(self.calibration)
        try:
            self._safe()
            pose = self.source.flange_pose()
            from actions.model_client.square_alignment import compose
            current_eef = compose(pose, self.calibration["flange_from_eef"])
            target, (dp, dr, grip) = calculate_target_eef(
                current_eef, action, self.calibration["world_from_base"][1],
                self.max_translation_m, self.max_rotation_rad)
            requested = "open" if grip < 0 else "close" if grip > 0 else None
            grasp_range = self.calibration.get("grasp_width_m")
            bind_on_command = self.calibration.get("bind_on_close_cmd") is True
            if requested == "close" and not bind_on_command and (
                not isinstance(grasp_range, list) or len(grasp_range) != 2
                or not all(type(v) in (int, float) and math.isfinite(v) for v in grasp_range)
                or not 0 < grasp_range[0] < grasp_range[1] <= 0.11
            ):
                raise RuntimeError("explicit nonzero grasp_width_m range required for close feedback")
            if self.robot.getMode() != self.rdk.Mode.NRT_CARTESIAN_MOTION_FORCE:
                raise RuntimeError("Flexiv must already be in approved Cartesian force mode")
            self.robot.sendCartesianMotionForce([*target[0], target[1][3], *target[1][:3]], [0.0]*6, 0.01, 0.1)
            grip_error = []
            grip_thread = None
            if requested and requested != self.gripper_request:
                fb = self.source.gripper_status
                if not fb.get("feedback_valid"):
                    raise RuntimeError("gripper feedback invalid before command")
                width = fb["max_width_m"] if grip < 0 else 0.0
                def send_gripper():
                    try:
                        self.gripper.move(width, 0.02, 10)
                    except BaseException as exc:
                        grip_error.append(exc)
                grip_thread = threading.Thread(target=send_gripper, daemon=True)
                grip_thread.start()
                self.gripper_request = requested
            deadline = time.monotonic() + self.timeout_s
            stable = 0
            grip_stable = 0
            while time.monotonic() < deadline:
                self._safe()
                if grip_error:
                    raise RuntimeError(f"Grav command failed: {grip_error[0]}")
                actual = compose(self.source.flange_pose(), self.calibration["flange_from_eef"])
                pos_error = math.dist(actual[0], target[0])
                dot = abs(sum(a*b for a,b in zip(actual[1], target[1])))
                pose_ok = pos_error <= 0.002 and 2*math.acos(min(1.0, dot)) <= math.radians(2)
                grasp_confirmed = False
                if requested:
                    feedback = self.source.gripper_status
                    if not feedback["feedback_valid"]:
                        raise RuntimeError("gripper feedback invalid")
                    if requested == "open":
                        if not feedback["is_moving"] and feedback["width_m"] < feedback["max_width_m"] - 0.002:
                            raise RuntimeError("Grav open feedback did not reach open position")
                    else:
                        if not bind_on_command:
                            force = feedback.get("force_n")
                            contact_min = self.calibration.get("grasp_contact_force_min_n")
                            force_ok = force is None or (
                                type(force) in (int, float) and math.isfinite(force)
                                and (contact_min is None or abs(force) >= contact_min)
                            )
                            in_range = grasp_range[0] <= feedback["width_m"] <= grasp_range[1]
                            grip_stable = grip_stable + 1 if (
                                not feedback["is_moving"] and in_range and force_ok
                            ) else 0
                            grasp_confirmed = grip_stable >= int(self.calibration.get("grasp_stable_frames", 3))
                stable = stable + 1 if pose_ok else 0
                # Do not report command-based tracking as a measured grasp. Propagate
                # asynchronous move errors before returning or allowing another command.
                if stable >= 2 and (grip_thread is None or not grip_thread.is_alive()):
                    if grip_error:
                        raise RuntimeError(f"Grav command failed: {grip_error[0]}")
                    if requested == "open" and feedback["is_moving"]:
                        time.sleep(0.05)
                        continue
                    if requested != "close" or grasp_confirmed or bind_on_command:
                        return {
                            "target_eef": target, "gripper": requested,
                            "grasp_confirmed": grasp_confirmed,
                            "close_command_sent": requested == "close" and grip_thread is not None,
                            "grasp_reason": "stable calibrated width feedback" if grasp_confirmed else None,
                        }
                time.sleep(0.05)
            if grip_error:
                raise RuntimeError(f"Grav command failed: {grip_error[0]}")
            if requested == "close" and (grip_thread is None or not grip_thread.is_alive()):
                # Arrival without a qualifying width is a valid empty-grasp result, not a bind.
                if stable >= 2:
                    return {"target_eef": target, "gripper": requested,
                            "grasp_confirmed": False,
                            "grasp_reason": "stable calibrated width feedback was not observed"}
            raise TimeoutError("action protection deadline exceeded")
        except BaseException:
            self.gripper.stop()
            self.robot.stop()
            raise
