"""Run the CLI with a read-only RDK stub and the real SocketPolicy on loopback."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import math
from pathlib import Path
import socket
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import client
from actions.model_client.sirius_control import finite_action
from actions.model_client.square_alignment import SquareAlignment

CAL = Path(__file__).with_name("square_calibration.side_mount.trial.json")
NUT = Path(__file__).with_name("square_nut_virtual.json")
OPTIONS = ["--square-calibration", str(CAL), "--object-file", str(NUT), "--fixed-object"]


def serve(listener, actions):
    conn, _ = listener.accept()
    conn.settimeout(3)
    requests = []
    with conn, conn.makefile("rb") as stream:
        for action in [None, *actions]:
            request = json.loads(stream.readline())
            requests.append(request)
            reply = {"episode_id": request["episode_id"], "status": "ok"}
            if action is None:
                reply["type"] = "episode_started"
            else:
                reply.update(type="action", seq=request["seq"], action=action)
            conn.sendall((json.dumps(reply) + "\n").encode())
        if stream.readline():
            raise AssertionError("unexpected extra frame")
    return requests


class LiveTests(unittest.TestCase):
    def setUp(self):
        # A write, including stop/enable/mode changes during cleanup, fails the test.
        self.robot = Mock(spec_set=["isConnected", "getRobotStates", "disconnect"])
        self.robot.isConnected.return_value = True
        self.grip = Mock(spec_set=["getGripperStates"])
        self.rdk = SimpleNamespace(
            Robot=Mock(return_value=self.robot), Gripper=Mock(return_value=self.grip),
            RobotStates=SimpleNamespace, GripperStates=SimpleNamespace)
        self.robot.getRobotStates.side_effect = self.read_arm
        self.grip.getGripperStates.side_effect = self.read_grip
        sdk = patch("actions.model_client.observations.load_rdk", return_value=self.rdk)
        guard = patch("client.GuardedController", side_effect=AssertionError("controller created"))
        self.load = sdk.start()
        self.guard = guard.start()
        self.addCleanup(sdk.stop)
        self.addCleanup(guard.stop)

    def read_arm(self, states):
        x = 0.1 * self.robot.getRobotStates.call_count
        states.flangePose = [x, 0, 0, 1, 0, 0, 0]
        states.tcpPose = [x, 0, 0.15, 1, 0, 0, 0]

    @staticmethod
    def read_grip(states):
        states.width, states.maxWidth, states.isMoving = 0.08, 0.1, False

    def cli(self, *args):
        output = io.StringIO()
        with patch.object(sys, "argv", ["client.py", *args]), redirect_stdout(output), redirect_stderr(io.StringIO()):
            client.main()
        return [json.loads(line) for line in output.getvalue().splitlines() if line.startswith("{")]

    def live(self, actions):
        with socket.socket() as listener, ThreadPoolExecutor(max_workers=1) as pool:
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            listener.settimeout(3)
            future = pool.submit(serve, listener, actions)
            frames = self.cli("--live-dry-run", *OPTIONS, "--bind-on-close-cmd",
                              "--server-ip", "127.0.0.1", "--port", str(listener.getsockname()[1]),
                              "--interval", "0", "--count", str(len(actions)))
            return frames, future.result()

    def test_live_source_and_socket_no_writes(self):
        original = NUT.read_bytes()
        actions = [[0, 1, 0, 0, 0, 0, 1], [0]*7, [0]*6 + [-1.000158]]
        frames, requests = self.live(actions)
        self.rdk.Robot.assert_called_once_with("192.168.2.101", "192.168.2.200")
        self.rdk.Gripper.assert_called_once_with(self.robot)
        self.assertEqual(self.robot.getRobotStates.call_count, 4)  # startup plus three observations
        self.assertEqual(self.grip.getGripperStates.call_count, 4)
        self.robot.disconnect.assert_called_once()
        self.guard.assert_not_called()
        self.assertEqual(requests[0]["type"], "start_episode")
        for i, request in enumerate(requests[1:], 1):
            self.assertEqual(request["episode_id"], requests[0]["episode_id"])
            self.assertEqual((request["type"], request["seq"]), ("observation", i))
            self.assertGreater(request["timestamp"], 0)
            self.assertEqual(request["gripper_state"]["width_m"], 0.08)
            obs = request["obs"]
            self.assertEqual(obs["robot0_gripper_qpos"], [0.04, -0.04])
            self.assertAlmostEqual(obs["robot0_eef_pos"][0], 0.1*(i+1))
            self.assertAlmostEqual(obs["robot0_eef_pos"][1], 0.15*math.sin(math.radians(105)))
            self.assertAlmostEqual(obs["robot0_eef_pos"][2], 0.15*math.cos(math.radians(105)))
            self.assertEqual(len(obs["object"]), 14)
            self.assertAlmostEqual(obs["object"][0], 0.45 + 0.1*(i-1))
        self.assertEqual(NUT.read_bytes(), original)
        self.assertEqual([f["virtual_nut_attached"] for f in frames], [True, True, False])
        self.assertEqual([f["gripper"] for f in frames], ["close", "hold", "open"])
        self.assertEqual([f["raw_action"] for f in frames], actions)
        self.assertTrue(all(f["mode"] == "live-dry-run" and f["hardware_writes"] == 0 for f in frames))
        for key, step in [("target_eef_base", 0.05), ("limited_target_eef_base", 0.01)]:
            pos, quat = frames[0][key]
            self.assertAlmostEqual(pos[0], 0.2)
            self.assertAlmostEqual(pos[1], step*math.cos(math.radians(105)))
            self.assertAlmostEqual(pos[2], 0.15 + step*math.sin(math.radians(105)))
            self.assertEqual(quat, [0, 0, 0, 1])
        self.assertTrue(frames[-1]["action_clipped"])
        self.assertEqual(frames[-1]["action"][6], -1)
        self.assertEqual(finite_action(actions[-1])[6], -1.0)
        with self.assertRaises(ValueError):
            finite_action([0]*6 + [-1.05])

    def test_invalid_action_disconnects_without_control(self):
        with self.assertRaisesRegex(SystemExit, "7 numbers"):
            self.live([[0]*6])
        self.robot.disconnect.assert_called_once()
        self.guard.assert_not_called()
        for value in [float("inf"), float("nan"), True, "0"]:
            with self.assertRaises(ValueError):
                finite_action([0]*6 + [value], clip_for_preview=True)

    def test_trial_and_virtual_files(self):
        self.assertIs(json.loads(CAL.read_text(encoding="utf-8"))["verified"], True)
        square = SquareAlignment.from_file(CAL, "left")
        self.assertEqual(square.world_from_base[0], [0]*3)
        self.assertAlmostEqual(square.world_from_base[1][0], math.sin(math.radians(-52.5)))
        self.assertAlmostEqual(square.world_from_base[1][3], math.cos(math.radians(-52.5)))
        self.assertEqual(square.flange_from_eef, ([0, 0, 0.15], [0, 0, 0, 1]))
        nut = json.loads(NUT.read_text(encoding="utf-8"))
        self.assertEqual(nut["frame"], "square_world")
        self.assertEqual(nut["position_m"], [0.45, 0.17, -0.31])
        self.assertEqual(nut["quaternion_xyzw"], [0, 0, 0, 1])

    def test_mode_guards_and_offline_default(self):
        with patch("client.socket.create_connection", side_effect=AssertionError("network")) as connect:
            for mode in [[], ["--dry-run"]]:
                self.assertEqual(self.cli(*mode, *OPTIONS, "--count", "1")[0]["mode"], "dry-run")
            for other in ["--execute", "--dry-run"]:
                with self.assertRaises(SystemExit):
                    self.cli("--live-dry-run", other, *OPTIONS)
            with self.assertRaises(SystemExit):
                self.cli("--live-dry-run", "--source", "mock", *OPTIONS)
            unverified = ["--square-calibration",
                          "actions/model_client/square_calibration.side_mount.example.json",
                          "--object-file", str(NUT), "--fixed-object"]
            with self.assertRaisesRegex(SystemExit, "unverified calibration"):
                self.cli("--execute", *unverified, "--bind-on-close-cmd")
            connect.assert_not_called()
        self.load.assert_not_called()
        self.guard.assert_not_called()


if __name__ == "__main__":
    unittest.main()
