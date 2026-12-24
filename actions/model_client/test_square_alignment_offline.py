"""Offline multi-frame regressions: python3 -m unittest actions.model_client.test_square_alignment_offline"""
import contextlib
import io
import json
import math
import subprocess
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace

from client import run
from actions.model_client.observations import gripper_feedback
from actions.model_client.square_alignment import SquareAlignment, compose, inverse, rotate
from actions.model_client.sirius_control import (GuardedController, calculate_target_eef,
    finite_action, target_pose, world_delta_to_base)

CAL_PATH = "actions/model_client/square_calibration.side_mount.example.json"


class FakeRobot:
    def __init__(self, source, mode="ok", arrive=True, fault=False, force=0.0, joint_limit=False):
        self.source, self.mode, self.arrive = source, mode, arrive
        self.fault, self.force, self.joint_limit = fault, force, joint_limit
        self.stopped = False
        self.writes = []

    def isConnected(self): return True
    def isFault(self): return self.fault
    def isEstopReleased(self): return True
    def isRecoveryState(self): return False
    def isOperational(self, _): return True
    def info(self): return SimpleNamespace(qMin=[-3]*7, qMax=[3]*7)
    def getMode(self): return self.mode
    def stop(self): self.stopped = True; self.writes.append("stop")
    def sendCartesianMotionForce(self, pose, wrench, speed, acc):
        self.writes.append((pose, wrench, speed, acc))
        if self.arrive:
            x, y, z, w, qx, qy, qz = pose
            self.source.flange = ([x, y, z], [qx, qy, qz, w])
    def raise_force(self): self.force = 50.0


class FakeGrip:
    def __init__(self):
        self.stopped = False
        self.width = 0.04
        self.maxWidth = 0.08
        self.isMoving = False
        self.writes = []
    def move(self, width, speed, force):
        self.writes.append((width, speed, force))
        self.width = self.maxWidth if width > 0 else 0.04
    def stop(self): self.stopped = True; self.writes.append("stop")


class FakeSource:
    def __init__(self, *, arrive=True, mode="ok", fault=False, force=0.0, joint_limit=False):
        self.flange = ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
        self.gripper = FakeGrip()
        self.robot_states = SimpleNamespace(extWrenchInBase=[0.0]*6, q=[0.0]*7,
                                            tcpPose=[0.0,0.0,0.0,1.0,0.0,0.0,0.0])
        self.gripper_status = self._grip_status()
        self.robot = FakeRobot(self, mode, arrive, fault, force, joint_limit)
        self.reads = 0
    def _grip_status(self):
        return {"feedback_valid": True, "width_m": self.gripper.width,
                "max_width_m": self.gripper.maxWidth, "is_moving": self.gripper.isMoving,
                "force_n": 0.0, "state": "closed"}
    def read(self):
        self.reads += 1
        self.pose_timestamp = time.time()
        self.robot_states.extWrenchInBase = [self.robot.force, 0, 0, 0, 0, 0]
        self.robot_states.q = [3.0 if self.robot.joint_limit else 0.0]*7
        self.robot_states.tcpPose = [*self.flange[0], self.flange[1][3], *self.flange[1][:3]]
        self.gripper_status = self._grip_status()
        return {"robot0_eef_pos": self.flange[0][:], "robot0_eef_quat": self.flange[1][:],
                "robot0_gripper_qpos": [self.gripper.width/2, -self.gripper.width/2]}
    def flange_pose(self): return self.flange


class FakePolicy:
    def __init__(self, actions): self.actions, self.seen = actions, []
    def start_episode(self, episode_id): self.episode_id = episode_id
    def act(self, observation, seq, timestamp):
        self.seen.append((seq, observation, timestamp))
        if seq > len(self.actions): raise AssertionError("unexpected policy frame")
        return self.actions[seq-1]


class OfflineTests(unittest.TestCase):
    def setUp(self):
        self.cal = SquareAlignment.from_file(CAL_PATH, "left")
        with open(CAL_PATH, encoding="utf-8") as file:
            self.cal_data = json.load(file)
        self.cal_data.update({"verified": True, "example_only": False,
                              "world_from_base": {"position_m": [0,0,0], "quaternion_xyzw": [0,0,0,1]},
                              "flange_from_eef": {"position_m": [0,0,0], "quaternion_xyzw": [0,0,0,1]},
                              "grasp_width_m": [0.03, 0.06], "grasp_stable_frames": 3})

    def args(self, execute=False, count=3):
        return SimpleNamespace(execute=execute, count=count, interval=0.0, square_calibration=None,
                               object_file=None, fixed_object=False, print_observation=False)

    def controller(self, source, timeout=0.25, force_limit_n=40.0):
        return GuardedController(source, SimpleNamespace(Mode=SimpleNamespace(NRT_CARTESIAN_MOTION_FORCE="ok")),
                                 self.cal_data, timeout_s=timeout, force_limit_n=force_limit_n)

    def test_rdk_gripper_force_is_signed(self):
        status = SimpleNamespace(width=0.06, maxWidth=0.10, isMoving=False, force=-0.3)
        self.assertEqual(gripper_feedback(status)["force_n"], -0.3)
        status.force = 0.3
        self.assertEqual(gripper_feedback(status)["force_n"], 0.3)
        status.force = float("nan")
        with self.assertRaisesRegex(ValueError, "force feedback invalid"):
            gripper_feedback(status)

    def test_negative_closing_force_meets_contact_threshold(self):
        source = FakeSource()
        source_read = source.read

        def read_with_closing_force():
            observation = source_read()
            source.gripper_status["force_n"] = -0.3
            return observation

        source.read = read_with_closing_force
        self.cal_data["grasp_contact_force_min_n"] = 0.2
        result = self.controller(source).dispatch([0, 0, 0, 0, 0, 0, 1])
        self.assertTrue(result["grasp_confirmed"])

    def test_side_mount_uses_left_base_as_world_origin(self):
        self.assertEqual(list(self.cal.world_from_base[0]), [0, 0, 0])
        pose = ([.16, .25, -.32], [0, 0, 0, 1])
        pos, _ = compose(self.cal.world_from_base, pose)
        for actual, expected in zip(pos, rotate(self.cal.world_from_base[1], pose[0])):
            self.assertAlmostEqual(actual, expected)

    def test_bind_on_command_includes_first_motion_without_rebinding(self):
        source = FakeSource()
        self.cal_data.pop("grasp_width_m")
        self.cal_data["bind_on_close_cmd"] = True
        args = self.args(execute=True, count=4)
        args.bind_on_close_cmd = True
        square = SquareAlignment(self.cal_data, "left")
        close = [.1, 0, 0, 0, 0, 0, 1]
        policy = FakePolicy([close, close, [0]*6 + [-1], [0]*6 + [1]])
        def nut(seq):
            return {"frame":"square_world", "timestamp":time.time(),
                    "position_m":[.1, 0, 0], "quaternion_xyzw":[0, 0, 0, 1]}
        run(args, {"source":source, "policy":policy, "controller":self.controller(source),
                   "square":square, "object_provider":nut})
        for (_, obs, _), x in zip(policy.seen, [.1, .105, .110, .1]):
            self.assertAlmostEqual(obs["object"][0], x)
        self.assertEqual(len(source.gripper.writes), 3)
        self.assertTrue(square.attached)

    def test_mount_inverse_and_world_to_base_full_action(self):
        q = self.cal.world_from_base[1]
        self.assertAlmostEqual(math.hypot(*rotate(q, [0, 1, 0])), 1.0)
        base = rotate(q, [0, 1, 0])
        self.assertAlmostEqual(base[1], math.cos(math.radians(105)), places=8)
        self.assertAlmostEqual(base[2], -math.sin(math.radians(105)), places=8)
        action = [0.2, -0.4, 0.6, 0.3, -0.7, 0.5, 0.25]
        dp, dr, grip = world_delta_to_base(action, q)
        expected_t = rotate([-q[0], -q[1], -q[2], q[3]], [0.01, -0.02, 0.03])
        expected_r = rotate([-q[0], -q[1], -q[2], q[3]], [0.15, -0.35, 0.25])
        for got, expected in zip(dp, expected_t): self.assertAlmostEqual(got, expected, places=9)
        for got, expected in zip(dr, expected_r): self.assertAlmostEqual(got, expected, places=9)
        self.assertEqual(grip, .25)
        pose = ([.2,-.3,.4], [.1,.2,.3,math.sqrt(.86)])
        got = target_pose(pose, ([.001,.002,.003],[.01,-.02,.03],0), None)
        self.assertAlmostEqual(math.hypot(*got[1]), 1.0)
        for value in inverse(compose(pose, inverse(pose)))[0]: self.assertAlmostEqual(value, 0, places=12)
        with self.assertRaises(ValueError): finite_action([0,0,0,0,0,0,float("nan")])

    def test_default_cli_and_dry_run_are_multiframe_read_only(self):
        for argv in ([], ["--dry-run"]):
            proc = subprocess.run([sys.executable, "client.py", "--count", "3", *argv],
                                  capture_output=True, text=True, timeout=3)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            rows = [json.loads(line) for line in proc.stdout.splitlines()]
            self.assertEqual([row["seq"] for row in rows], [1,2,3])
            self.assertTrue(all(row["hardware_writes"] == 0 for row in rows))

    def test_injected_dry_run_uses_shared_loop_no_writes(self):
        source, policy = FakeSource(), FakePolicy([[0]*7, [0]*7])
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            run(self.args(count=2), {"source": source, "policy": policy})
        self.assertEqual(len(policy.seen), 2)
        self.assertEqual(source.robot.writes, [])
        self.assertEqual(source.gripper.writes, [])

    def test_injected_execute_multiframe_grasp_follow_release(self):
        source = FakeSource()
        square = SquareAlignment.from_file(CAL_PATH, "left")
        policy = FakePolicy([[0,0,0,0,0,0,1], [.1,0,0,0,0,0,0], [0,0,0,0,0,0,-1]])
        def nut(seq): return {"frame":"square_world", "timestamp":time.time(),
                              "position_m":[.1,0,0], "quaternion_xyzw":[0,0,0,1]}
        # Tracking frame is independent of the robot action and synchronous to each fake read.
        run(self.args(execute=True, count=3), {"source":source, "policy":policy,
            "controller":self.controller(source), "square":square, "object_provider":nut})
        self.assertEqual(len(policy.seen), 3)
        self.assertGreaterEqual(len(source.robot.writes), 3)
        self.assertEqual(len(source.gripper.writes), 2)
        before = policy.seen[1][1]["object"]
        after = policy.seen[2][1]["object"]
        self.assertGreater(math.dist(before[:3], after[:3]), .0049)
        for a, b in zip(before[7:14], after[7:14]): self.assertAlmostEqual(a, b, places=8)
        self.assertTrue(all(isinstance(frame[2], (int, float)) for frame in policy.seen))
        self.assertFalse(square.attached)
        self.assertIsNone(square.eef_from_nut)
        self.assertAlmostEqual(source.flange[0][0], .005, places=6)

    def test_empty_grasp_remains_unbound(self):
        source = FakeSource()
        source.gripper.width = 0.0
        source.gripper_status = source._grip_status()
        source.gripper.move = lambda width, speed, force: (source.gripper.writes.append((width,speed,force)), setattr(source.gripper, "width", 0.0))
        ctrl = self.controller(source)
        result = ctrl.dispatch([0,0,0,0,0,0,1])
        self.assertFalse(result["grasp_confirmed"])
        self.assertIn("not observed", result["grasp_reason"])
        self.assertFalse(source.robot.stopped)

    def test_default_mode_requires_width_range_and_does_not_bind_outside_it(self):
        source = FakeSource()
        no_range = dict(self.cal_data); no_range.pop("grasp_width_m")
        with self.assertRaisesRegex(RuntimeError, "grasp_width_m"):
            GuardedController(source, SimpleNamespace(Mode=SimpleNamespace(NRT_CARTESIAN_MOTION_FORCE="ok")), no_range).dispatch([0,0,0,0,0,0,1])
        source = FakeSource()
        source.gripper.move = lambda width, speed, force: (source.gripper.writes.append((width,speed,force)), setattr(source.gripper, "width", .075))
        source.gripper.isMoving = True
        source.gripper_status = source._grip_status()
        result = self.controller(source).dispatch([0,0,0,0,0,0,1])
        self.assertFalse(result["grasp_confirmed"])
        self.assertFalse(source.robot.stopped)

    def test_bind_on_close_cmd_ignores_width_and_tracks_until_release(self):
        source = FakeSource()
        source.gripper.move = lambda width, speed, force: (source.gripper.writes.append((width,speed,force)), setattr(source.gripper, "width", .075))
        source.gripper.isMoving = True
        data = dict(self.cal_data); data.pop("grasp_width_m"); data["bind_on_close_cmd"] = True
        controller = GuardedController(source, SimpleNamespace(Mode=SimpleNamespace(NRT_CARTESIAN_MOTION_FORCE="ok")), data)
        result = controller.dispatch([0,0,0,0,0,0,1])
        self.assertTrue(result["close_command_sent"])
        self.assertFalse(result["grasp_confirmed"])
        self.assertTrue(source.gripper_status["is_moving"])
        square = SquareAlignment.from_file(CAL_PATH, "left")
        square.set_grasped(source.flange_pose(), ([.1,0,0],[0,0,0,1]), dict(source.gripper_status, feedback_valid=True), bind_on_close_cmd=True)
        original = square.eef_from_nut
        controller.dispatch([.1,0,0,0,0,0,1])
        self.assertEqual(len(source.gripper.writes), 1)
        observed = square.observation(source.flange_pose(), source.gripper_status, time.time(),
            {"frame":"square_world", "timestamp":time.time(), "position_m":[9,9,9], "quaternion_xyzw":[0,0,0,1]})
        self.assertNotEqual(observed["object"][:3], [9,9,9])
        self.assertEqual(square.eef_from_nut, original)
        square.release(); self.assertFalse(square.attached)
        square.set_grasped(source.flange_pose(), ([.2,0,0],[0,0,0,1]), dict(source.gripper_status, feedback_valid=True), bind_on_close_cmd=True)
        self.assertTrue(square.attached)

    def test_timeout_force_limit_and_joint_limit_stop_and_abort_following_frames(self):
        for source in (FakeSource(arrive=False), FakeSource(force=45), FakeSource(joint_limit=True)):
            policy = FakePolicy([[0.2,0,0,0,0,0,0], [0,0,0,0,0,0,0]])
            with self.assertRaises((TimeoutError, RuntimeError)):
                run(self.args(execute=True, count=2), {"source":source, "policy":policy,
                    "controller":self.controller(source, timeout=.08)})
            self.assertEqual(len(policy.seen), 1)
            self.assertTrue(source.robot.stopped)
            self.assertTrue(source.gripper.stopped)

    def test_external_force_limit_defaults_to_40_and_accepts_override(self):
        source = FakeSource(force=35.0)
        self.controller(source)._safe()
        with self.assertRaisesRegex(RuntimeError, "external force limit"):
            self.controller(source, force_limit_n=34.0)._safe()
        self.assertEqual(source.robot.writes, [])

    def test_external_force_limit_rejects_invalid_values(self):
        for limit in (0, -1, float("nan"), float("inf"), True):
            with self.subTest(limit=limit), self.assertRaisesRegex(ValueError, "finite positive"):
                self.controller(FakeSource(), force_limit_n=limit)

    def test_mode_failure_stops_and_does_not_issue_motion(self):
        source = FakeSource(mode="wrong")
        with self.assertRaises(RuntimeError): self.controller(source).dispatch([0]*7)
        self.assertEqual(source.robot.writes, ["stop"])
        self.assertTrue(source.gripper.stopped)

    def test_tcp_calibration_disagreement_fails_closed(self):
        source = FakeSource()
        original_read = source.read
        def bad_read():
            observation = original_read()
            source.robot_states.tcpPose[0] += .01
            return observation
        source.read = bad_read
        with self.assertRaises(RuntimeError): self.controller(source).dispatch([0]*7)
        self.assertEqual(source.robot.writes, ["stop"])

    def test_single_step_translation_and_rotation_norm_limits(self):
        source = FakeSource()
        ctrl = self.controller(source)
        result = ctrl.dispatch([1,1,1,1,1,1,0])
        target = result["target_eef"]
        self.assertLessEqual(math.dist(source.flange[0], [0,0,0]), .0100001)
        self.assertLessEqual(2*math.acos(min(1, abs(target[1][3]))), .100001)
        self.assertTrue(source.robot.writes)

    def test_fixed_object_execute_syncs_immutable_file_and_rejects_live_stale(self):
        source = FakeSource()
        square = SquareAlignment.from_file(CAL_PATH, "left")
        policy = FakePolicy([[0]*7, [0]*7])
        controller = self.controller(source)
        record = {"frame":"square_world", "timestamp":1.0,
                  "position_m":[.1,.2,.3], "quaternion_xyzw":[0,0,0,1]}
        with tempfile.NamedTemporaryFile("w+", encoding="utf-8") as file:
            json.dump(record, file); file.flush(); file.seek(0); original = file.read()
            args = self.args(execute=True, count=2)
            args.square_calibration = CAL_PATH
            args.object_file = file.name
            args.fixed_object = True
            run(args, {"source":source, "policy":policy, "controller":controller, "square":square})
            self.assertEqual(file.read(), "")
            file.seek(0); self.assertEqual(file.read(), original)
        self.assertEqual(len(policy.seen), 2)
        self.assertGreater(policy.seen[1][2], policy.seen[0][2])
        self.assertEqual(len(source.robot.writes), 2)

        stale_source = FakeSource()
        stale_policy = FakePolicy([[0]*7])
        stale_square = SquareAlignment.from_file(CAL_PATH, "left")
        args = self.args(execute=True, count=1)
        args.square_calibration = CAL_PATH
        with tempfile.NamedTemporaryFile("w", encoding="utf-8") as file:
            json.dump(record, file); file.flush(); args.object_file = file.name
            with self.assertRaises(ValueError):
                run(args, {"source":stale_source, "policy":stale_policy,
                    "controller":self.controller(stale_source), "square":stale_square})
        self.assertEqual(stale_policy.seen, [])
        self.assertEqual(stale_source.robot.writes, [])

    def test_square_dry_run_and_sim_execute_share_nontrivial_base_target(self):
        source = FakeSource()
        source.flange = ([.21,-.14,.37], [.1,.2,-.15,math.sqrt(.9275)])
        cal = json.loads(json.dumps(self.cal_data))
        cal["world_from_base"] = {"position_m":[-.56,.03,1.0],
                                  "quaternion_xyzw":[-.7933533403,0,0,.6087614290]}
        cal["flange_from_eef"] = {"position_m":[.02,-.01,.15],
                                  "quaternion_xyzw":[.1,-.05,.02,math.sqrt(.9871)]}
        mount = cal["world_from_base"]["quaternion_xyzw"]
        tool = ([.02,-.01,.15], cal["flange_from_eef"]["quaternion_xyzw"])
        square = SquareAlignment.from_file(CAL_PATH, "left")
        square.world_from_base = ((-.56,.03,1.0), mount)
        square.flange_from_eef = tool
        action = [0.2,-0.1,0.3,0.4,0.2,-0.3,0]
        expected, _ = calculate_target_eef(compose(source.flange_pose(), tool), action, mount)
        zero, _ = calculate_target_eef(compose(source.flange_pose(), tool), [0]*7, mount)
        self.assertEqual(zero, compose(source.flange_pose(), tool))

        with tempfile.NamedTemporaryFile("w", encoding="utf-8") as cfg, tempfile.NamedTemporaryFile("w", encoding="utf-8") as obj:
            json.dump(cal, cfg); cfg.flush()
            json.dump({"frame":"square_world", "timestamp":time.time(), "position_m":[0,0,0],
                       "quaternion_xyzw":[0,0,0,1]}, obj); obj.flush()
            args = self.args(count=1); args.square_calibration=cfg.name; args.object_file=obj.name
            args.fixed_object=True
            output=io.StringIO()
            with contextlib.redirect_stdout(output):
                run(args, {"source":source, "policy":FakePolicy([action]), "square":square})
            dry_target=json.loads(output.getvalue())["target_eef_base"]
            for p, q in zip(dry_target[0], expected[0]): self.assertAlmostEqual(p,q,places=10)
            for p, q in zip(dry_target[1], expected[1]): self.assertAlmostEqual(p,q,places=10)
            self.assertEqual(source.robot.writes, [])
            class CaptureController:
                target = None
                def dispatch(self, action_value):
                    target, _ = calculate_target_eef(compose(source.flange_pose(), tool),
                                                     action_value, mount)
                    self.target = target
                    return {"target_eef":target, "grasp_confirmed":False}
            execute_args = self.args(execute=True, count=1)
            execute_args.square_calibration=cfg.name; execute_args.object_file=obj.name
            execute_args.fixed_object=True
            policy = FakePolicy([action])
            execute_controller = CaptureController()
            run(execute_args, {"source":source, "policy":policy, "controller":execute_controller,
                              "square":square})
            executed = execute_controller.target
        # Both entry paths use the shared conversion; dry-run issued zero robot/Grav writes.
        for p, q in zip(dry_target[0], executed[0]): self.assertAlmostEqual(p,q,places=10)
        for p, q in zip(dry_target[1], executed[1]): self.assertAlmostEqual(p,q,places=10)


if __name__ == "__main__": unittest.main()
