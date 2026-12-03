"""Tests for the follow loop, the pypot compatibility shim, and the demo."""

import os
import shutil
import tempfile
import unittest

import numpy as np

import arm_follow
from arm_follow import (
    DEFAULT_DELTA,
    configure_robot,
    effector,
    follow_hand,
    ik_goto,
    make_robot,
    run,
    tracking_error,
)


class Chain:
    def __init__(self, position):
        self.position = np.array(position, dtype=float)
        self.calls = []

    def goto(self, position, orientation, duration, wait=False, accurate=False):
        self.calls.append((np.array(position, dtype=float), orientation, duration, wait, accurate))
        self.position = np.array(position, dtype=float)


class OldChain:
    """pypot 3 style: goto(position, duration, wait=...)."""

    def __init__(self):
        self.end_effector = np.array([0.2, 0.0, 0.1])
        self.position = np.array([9.0, 9.0, 9.0])
        self.got = None

    def goto(self, position, duration, wait=False):
        self.got = (np.array(position, dtype=float), duration, wait)
        self.end_effector = np.array(position, dtype=float)


class FakePoppy:
    def __init__(self):
        self.l_arm_chain = Chain([0.20, -0.15, 0.10])
        self.r_arm_chain = Chain([0.0, 0.0, 0.0])


class TestCompatibility(unittest.TestCase):
    def test_numpy_float_alias_is_available_for_ikpy(self):
        self.assertTrue(hasattr(np, "float"))

    def test_effector_prefers_the_old_end_effector_name(self):
        chain = OldChain()
        np.testing.assert_allclose(effector(chain), [0.2, 0.0, 0.1])

    def test_ik_goto_speaks_current_and_legacy_signatures(self):
        current = Chain([0.0, 0.0, 0.0])
        ik_goto(current, [0.1, 0.2, 0.3], 0.4, wait=True, accurate=True)
        position, orientation, duration, wait, accurate = current.calls[0]
        np.testing.assert_allclose(position, [0.1, 0.2, 0.3])
        self.assertIsNone(orientation)
        self.assertEqual(duration, 0.4)
        self.assertTrue(wait)
        self.assertTrue(accurate)

        legacy = OldChain()
        ik_goto(legacy, [0.3, 0.0, 0.2], 1.5, wait=True)
        got_position, got_duration, got_wait = legacy.got
        np.testing.assert_allclose(got_position, [0.3, 0.0, 0.2])
        self.assertEqual(got_duration, 1.5)
        self.assertTrue(got_wait)

    def test_follow_hand_commands_left_fingertip_plus_delta(self):
        poppy = FakePoppy()
        delta = np.array([-0.15, 0.0, 0.0])
        commanded = follow_hand(poppy, delta, duration=0.5, wait=True, accurate=True)
        np.testing.assert_allclose(commanded, [0.05, -0.15, 0.10])
        np.testing.assert_allclose(poppy.r_arm_chain.position, commanded)
        self.assertEqual(poppy.r_arm_chain.calls[0][2], 0.5)

    def test_default_delta_is_the_published_offset(self):
        np.testing.assert_allclose(DEFAULT_DELTA, [-0.15, 0.0, 0.0])


class TestDummyRobot(unittest.TestCase):
    def test_original_shift_and_follow_land(self):
        poppy = make_robot("dummy")
        try:
            home = effector(poppy.l_arm_chain).copy()
            ik_goto(
                poppy.l_arm_chain,
                home - DEFAULT_DELTA,
                0.25,
                wait=True,
                accurate=True,
            )
            left_error = np.linalg.norm(effector(poppy.l_arm_chain) - (home - DEFAULT_DELTA))
            commanded = follow_hand(poppy, DEFAULT_DELTA, duration=0.2, accurate=True)
            self.assertLess(left_error, 0.01)
            self.assertLess(np.linalg.norm(effector(poppy.r_arm_chain) - commanded), 0.01)
            self.assertLess(tracking_error(poppy, DEFAULT_DELTA), 0.01)
        finally:
            poppy.close()

    def test_compliance_matches_the_2019_assignments(self):
        poppy = make_robot("dummy")
        try:
            configure_robot(poppy)
            self.assertTrue(all(motor.compliant is False for motor in poppy.l_arm))
            self.assertTrue(all(motor.compliant is False for motor in poppy.r_arm))
            self.assertTrue(all(motor.compliant is True for motor in poppy.torso))
        finally:
            poppy.close()

    def test_run_stops_after_requested_steps(self):
        completed = run(
            simulator="dummy",
            steps=2,
            delay=0.0,
            move_duration=0.2,
            follow_duration=0.15,
        )
        self.assertEqual(completed, 2)

    def test_unknown_simulator_is_rejected(self):
        with self.assertRaises(ValueError):
            make_robot("arduino")

    def test_vrep_without_coppeliasim_raises(self):
        with self.assertRaises(OSError) as caught:
            make_robot("vrep")
        self.assertIn("CoppeliaSim", str(caught.exception))


class TestDemo(unittest.TestCase):
    def test_render_writes_png_and_gif(self):
        from demo_plot import render

        snapshots = []
        for index in range(3):
            spine = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 0.1], [0.0, 0.0, 0.18], [0.0, 0.0, 0.2]])
            tip = np.array([0.12, -0.16, 0.12 + 0.01 * index])
            left = np.vstack([spine, [[0.08, -0.1, 0.2], [0.12, -0.14, 0.16], tip]])
            right = left.copy()
            right[:, 0] -= 0.15
            snapshots.append(
                {
                    "left_arm": left,
                    "right_arm": right,
                    "left": tip,
                    "right": tip + np.array([-0.15, 0.0, 0.0]),
                    "commanded": tip + np.array([-0.15, 0.0, 0.0]),
                    "error": 0.0,
                }
            )
        directory = tempfile.mkdtemp(prefix="arm-follow-")
        try:
            result = render(snapshots, directory, stem="preview")
            self.assertTrue(os.path.getsize(result["png"]) > 1000)
            self.assertTrue(os.path.getsize(result["gif"]) > 1000)
            self.assertEqual(result["stats"]["frames"], 3)
        finally:
            shutil.rmtree(directory)

    def test_dummy_circle_stays_on_the_offset(self):
        from demo_plot import generate_demo

        directory = tempfile.mkdtemp(prefix="arm-follow-demo-")
        try:
            result = generate_demo(out_dir=directory, frames=6, duration=0.08)
        finally:
            shutil.rmtree(directory)
        self.assertLess(result["stats"]["max_m"], 0.01)
        self.assertEqual(result["stats"]["frames"], 6)


if __name__ == "__main__":
    unittest.main()
