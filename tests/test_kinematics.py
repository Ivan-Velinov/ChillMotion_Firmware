"""Unit tests for canonical ``chillmotion.kinematics`` and root ``cad_parameters`` shim."""

from __future__ import annotations

import math
import unittest

import cad_parameters as root_cad
from chillmotion import cad_parameters as pkg_cad
from chillmotion import config as cfg
from chillmotion.kinematics import (
    angle_to_grbl_deg,
    angle_to_steps,
    generate_wafer_pad_grid,
    grbl_deg_to_angle,
    solve_fk,
    solve_ik,
    steps_to_angle,
    unwrap_deg,
    worst_case_box_error_mm,
)


class TestCanonicalKinematics(unittest.TestCase):
    def test_root_cad_parameters_shim_matches_package(self) -> None:
        self.assertEqual(root_cad.D_MM, pkg_cad.D_MM)
        self.assertEqual(root_cad.L1_MM, pkg_cad.L1_MM)
        self.assertEqual(root_cad.L2_MM, pkg_cad.L2_MM)
        self.assertEqual(root_cad.WAFER_CENTER_IK_XY_MM, pkg_cad.WAFER_CENTER_IK_XY_MM)
        self.assertEqual(root_cad.HOME_END_EFFECTOR_IK_XY_MM, pkg_cad.HOME_END_EFFECTOR_IK_XY_MM)

    def test_home_pose_ik_fk_roundtrip(self) -> None:
        hx, hy = cfg.HOME_END_EFFECTOR_IK_XY_MM
        ik = solve_ik(hx, hy)
        self.assertAlmostEqual(ik.theta_l_deg, cfg.IK_HOME_ANGLE_LEFT_DEG, places=3)
        self.assertAlmostEqual(ik.theta_r_deg, cfg.IK_HOME_ANGLE_RIGHT_DEG, places=3)
        self.assertFalse(ik.near_singularity_warning)

        fk = solve_fk(ik.theta_l_deg, ik.theta_r_deg)
        self.assertTrue(fk.inside_chamber)
        self.assertLess(math.hypot(fk.x_mm - hx, fk.y_mm - hy), 1e-9)

    def test_calibration_sign_convention_consistency(self) -> None:
        cal = cfg.Calibration(
            home_offset_l_deg=1.25,
            home_offset_r_deg=-0.75,
            probe_offset_x_mm=-0.8309,
            probe_offset_y_mm=8.5396,
        )
        ik = solve_ik(0.0, cfg.WAFER_CENTER_Y_MM, cal=cal)
        fk = solve_fk(ik.theta_l_deg, ik.theta_r_deg, cal=cal)
        self.assertLess(math.hypot(fk.x_mm - 0.0, fk.y_mm - cfg.WAFER_CENTER_Y_MM), 1e-9)

        # GRBL angle mapping and step conversion must use the exact same home_offset sign
        gx, gy = angle_to_grbl_deg(ik.theta_l_deg, ik.theta_r_deg, cal=cal)
        self.assertAlmostEqual(gx, ik.theta_l_deg - cal.home_offset_l_deg, places=9)
        self.assertAlmostEqual(gy, ik.theta_r_deg - cal.home_offset_r_deg, places=9)
        tl_back, tr_back = grbl_deg_to_angle(gx, gy, cal=cal)
        self.assertAlmostEqual(tl_back, ik.theta_l_deg, places=9)
        self.assertAlmostEqual(tr_back, ik.theta_r_deg, places=9)

        # At calibrated physical home (IK_HOME + home_offset), steps must be 0
        s_l0 = angle_to_steps(
            cfg.IK_HOME_ANGLE_LEFT_DEG + cal.home_offset_l_deg,
            cfg.IK_HOME_ANGLE_LEFT_DEG,
            home_offset_deg=cal.home_offset_l_deg,
        )
        s_r0 = angle_to_steps(
            cfg.IK_HOME_ANGLE_RIGHT_DEG + cal.home_offset_r_deg,
            cfg.IK_HOME_ANGLE_RIGHT_DEG,
            home_offset_deg=cal.home_offset_r_deg,
        )
        self.assertEqual(s_l0, 0)
        self.assertEqual(s_r0, 0)
        self.assertAlmostEqual(
            steps_to_angle(0, cfg.IK_HOME_ANGLE_LEFT_DEG, home_offset_deg=cal.home_offset_l_deg),
            cfg.IK_HOME_ANGLE_LEFT_DEG + cal.home_offset_l_deg,
            places=9,
        )

    def test_edge_cases_singularity_and_chamber_guards(self) -> None:
        with self.assertRaises(ValueError):
            solve_ik(float("nan"), 200.0)
        with self.assertRaises(ValueError):
            solve_ik(0.0, float("inf"))
        with self.assertRaises(ValueError):
            solve_ik(-cfg.D_MM / 2.0, 0.0)  # Zero radius at left motor shaft
        with self.assertRaises(ValueError):
            solve_ik(0.0, 600.0)  # Out of reach
        with self.assertRaises(ValueError):
            solve_ik(0.0, 360.0)  # Outside 500 mm chamber

        # Near forearm-crossing singularity (y=380 mm -> gamma ~ 1.0 deg < 10 deg)
        ik_sing = solve_ik(0.0, 380.0, check_chamber=False, enforce_singularity=False)
        self.assertLess(ik_sing.transmission_deg, cfg.GAMMA_HARD_MIN_DEG)
        with self.assertRaises(ValueError):
            solve_ik(0.0, 380.0, check_chamber=False, enforce_singularity=True)

        # Raw GRBL boot angles (0, 0) produce out-of-chamber flipped pose -> inside_chamber=False
        fk_boot = solve_fk(0.0, 0.0)
        self.assertFalse(fk_boot.inside_chamber)

    def test_pad_grid_unwrap_and_worst_case_box_error(self) -> None:
        pads = generate_wafer_pad_grid()
        self.assertEqual(len(pads), 657)
        self.assertAlmostEqual(unwrap_deg(179.0, -179.0), 181.0, places=6)

        ik = solve_ik(0.0, cfg.WAFER_CENTER_Y_MM)
        half_deg_6_1 = 0.5 / ((cfg.FULL_STEPS_PER_REV * 16 * 6.0) / 360.0)
        err = worst_case_box_error_mm(
            0.0, cfg.WAFER_CENTER_Y_MM, ik.theta_l_deg, ik.theta_r_deg, half_deg_6_1
        )
        self.assertGreater(err, 0.0)
        self.assertLess(err, 0.25)


if __name__ == "__main__":
    unittest.main(verbosity=2)
