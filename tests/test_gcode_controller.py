"""Unit tests for canonical ``chillmotion.gcode`` explicit probing & return-to-home flags."""

from __future__ import annotations

import unittest

from chillmotion import config as cfg
from chillmotion.gcode import (
    GrblGcodeController,
    GrblNonBlockingStreamer,
    ProbeSafetyError,
    build_default_waypoints,
)


class TestGcodeControllerExplicitFlags(unittest.TestCase):
    def test_explicit_return_to_home_emits_zero_probe_deploy_at_home(self) -> None:
        ctrl = GrblGcodeController(demo_mode=True)
        wps = build_default_waypoints()  # (home, pad1..pad6) -> 6 probed pads
        prog = ctrl.plan_trajectory(wps, return_to_home=True)

        self.assertTrue(prog.has_return_to_home)
        self.assertEqual(prog.probed_waypoint_count, 6)
        self.assertEqual(len(prog.waypoint_cmd_ranges), 6)

        exec_lines = [raw.split(";", 1)[0].strip() for raw in prog.lines if raw.split(";", 1)[0].strip()]
        deploys = [i for i, c in enumerate(exec_lines) if c == cfg.PROBE_DEPLOY_CMD]
        g1s = [i for i, c in enumerate(exec_lines) if c.startswith("G1 ")]
        g4s = [i for i, c in enumerate(exec_lines) if c.startswith("G4 ")]

        self.assertEqual(len(deploys), 6)
        self.assertGreater(g1s[-1], deploys[-1])
        self.assertGreater(g1s[-1], g4s[-1])

    def test_explicit_per_waypoint_probe_mask(self) -> None:
        ctrl = GrblGcodeController(demo_mode=True)
        wps = (
            cfg.HOME_END_EFFECTOR_IK_XY_MM,
            (0.0, cfg.WAFER_CENTER_Y_MM),        # travel only (False)
            (20.0, cfg.WAFER_CENTER_Y_MM),       # probe (True)
            (-20.0, cfg.WAFER_CENTER_Y_MM),      # probe (True)
        )
        prog = ctrl.plan_trajectory(
            wps,
            probe_waypoints=[False, True, True],
            return_to_home=True,
        )
        self.assertEqual(prog.probed_waypoint_count, 2)
        self.assertEqual(len(prog.waypoint_cmd_ranges), 2)
        self.assertTrue(prog.has_return_to_home)

        # Mismatched mask length must raise ValueError
        with self.assertRaises(ValueError):
            ctrl.plan_trajectory(wps, probe_waypoints=[True, False])

    def test_manual_jog_always_retracts_and_probe_guard_blocks_deployed_g1(self) -> None:
        ctrl = GrblGcodeController(demo_mode=True)
        lines, _ = ctrl.plan_manual_jog(
            cfg.HOME_END_EFFECTOR_IK_XY_MM,
            (0.0, cfg.WAFER_CENTER_Y_MM),
            probe_currently_deployed=False,
        )
        exec_lines = [raw.split(";", 1)[0].strip() for raw in lines if raw.split(";", 1)[0].strip()]
        self.assertEqual(exec_lines[0], cfg.PROBE_RETRACT_CMD)

        buf: list[str] = []
        ctrl.emit_probe_deploy(buf)
        with self.assertRaises(ProbeSafetyError):
            ctrl.emit_g1_move(buf, 0.0, 180.0)

    def test_nonblocking_streamer_dry_run(self) -> None:
        ctrl = GrblGcodeController(demo_mode=True)
        prog = ctrl.plan_trajectory(build_default_waypoints()[:3], return_to_home=True)
        streamer = GrblNonBlockingStreamer.from_program(prog, auto_ack=True)
        t = 0.0
        while not streamer.is_done:
            streamer.poll(t)
            t = max(t + 0.001, streamer.next_ready_s)
        self.assertTrue(streamer.is_done)
        self.assertEqual(streamer.sent_count, len(streamer.commands))


if __name__ == "__main__":
    unittest.main(verbosity=2)
