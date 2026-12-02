import unittest

import numpy as np

from dp_route_navigation import (
    MAX_FORWARD_SPEED,
    MAX_SIDE_SPEED,
    MAX_YAW_SPEED,
    make_circle_route,
)
from dp_route_pose_navigation import (
    calculate_pose_command,
)
from route_control import (
    Keys,
    is_route_mode_supported,
    newly_pressed_keys,
    point_along_route,
    project_route_position,
    select_route_target,
)


class CalculatePoseCommandTests(unittest.TestCase):
    def setUp(self):
        self.forward = np.array([1.0, 0.0], dtype=np.float32)
        self.left = np.array([0.0, 1.0], dtype=np.float32)

    def test_s_route_does_not_command_reverse_motion(self):
        vx, _, _ = calculate_pose_command(
            "s_route", np.array([-2.0, 0.0]), self.forward, self.left
        )

        self.assertEqual(vx, 0.0)

    def test_velocity_commands_respect_sport_limits(self):
        vx, vy, vyaw = calculate_pose_command(
            "circle", np.array([0.0, 2.0]), self.forward, self.left
        )

        self.assertLessEqual(abs(vx), MAX_FORWARD_SPEED)
        self.assertLessEqual(abs(vy), MAX_SIDE_SPEED)
        self.assertLessEqual(abs(vyaw), MAX_YAW_SPEED)
        self.assertGreater(vy, 0.0)
        self.assertGreater(vyaw, 0.0)


class RouteModeTests(unittest.TestCase):
    def test_balance_stand_and_locomotion_modes_are_supported(self):
        self.assertTrue(is_route_mode_supported(1))
        self.assertTrue(is_route_mode_supported(3))

    def test_non_route_modes_are_rejected(self):
        self.assertFalse(is_route_mode_supported(5))
        self.assertFalse(is_route_mode_supported(7))


class SharedJoystickTests(unittest.TestCase):
    def test_key_press_is_reported_once_until_released(self):
        current, pressed = newly_pressed_keys(Keys.L2, 0)
        self.assertEqual(current, Keys.L2)
        self.assertEqual(pressed, Keys.L2)

        current, pressed = newly_pressed_keys(Keys.L2, current)
        self.assertEqual(pressed, 0)

        current, pressed = newly_pressed_keys(0, current)
        self.assertEqual((current, pressed), (0, 0))

        _, pressed = newly_pressed_keys(Keys.L2, current)
        self.assertEqual(pressed, Keys.L2)


class RouteProjectionTests(unittest.TestCase):
    def test_projects_pose_to_nearest_segment_in_forward_window(self):
        route = np.column_stack((np.arange(12, dtype=np.float32), np.zeros(12)))

        result = project_route_position(
            route,
            np.array([5.25, 0.2]),
            start_index=0,
            search_points=8,
        )

        self.assertIsNotNone(result)
        segment_index, fraction, cross_track_error, progress_offset = result
        self.assertEqual(segment_index, 5)
        self.assertAlmostEqual(fraction, 0.25)
        self.assertAlmostEqual(cross_track_error, 0.2)
        self.assertEqual(progress_offset, 5)

    def test_circle_projection_can_relocalize_around_the_closed_loop(self):
        route = make_circle_route(
            np.zeros(3, dtype=np.float32),
            np.array([1.0, 0.0, 0.0, 0.0]),
            radius=3.0,
            direction="counterclockwise",
        )
        position = route[30].copy()

        result = project_route_position(
            route,
            position,
            start_index=0,
            search_points=len(route) - 1,
        )

        self.assertIsNotNone(result)
        _, _, cross_track_error, _ = result
        self.assertLess(cross_track_error, 1e-5)

    def test_s_route_does_not_jump_to_a_later_parallel_segment(self):
        outbound = np.column_stack(
            (np.arange(15, dtype=np.float32), np.zeros(15, dtype=np.float32))
        )
        turnaround = np.array([[14.0, 1.0], [14.0, 2.0]], dtype=np.float32)
        return_leg = np.column_stack(
            (np.arange(14, -1, -1, dtype=np.float32), np.full(15, 2.0))
        )
        route = np.vstack((outbound, turnaround, return_leg))

        target, error = select_route_target(
            route,
            route_index=0,
            position=np.array([8.0, 2.0]),
            forward=np.array([-1.0, 0.0]),
        )

        self.assertIsNone(target)
        self.assertIn("route tracking error", error)

    def test_point_along_route_uses_distance_across_segments(self):
        route = np.array(
            [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
            dtype=np.float32,
        )

        target = point_along_route(
            route,
            segment_index=0,
            fraction=0.5,
            distance=1.0,
        )

        np.testing.assert_allclose(target, [1.0, 0.5])

    def test_lookahead_extends_until_target_is_in_front(self):
        route = np.array(
            [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
            dtype=np.float32,
        )

        target, error = select_route_target(
            route,
            route_index=0,
            position=np.array([0.0, 0.0]),
            forward=np.array([0.0, 1.0]),
            search_entire_loop=True,
        )

        self.assertIsNone(error)
        self.assertIsNotNone(target)
        self.assertGreater(float(target.point[1]), 0.0)

    def test_off_route_pose_is_rejected(self):
        route = np.array(
            [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
            dtype=np.float32,
        )

        target, error = select_route_target(
            route,
            route_index=0,
            position=np.array([10.0, 10.0]),
            forward=np.array([1.0, 0.0]),
            search_entire_loop=True,
        )

        self.assertIsNone(target)
        self.assertIn("route tracking error", error)


if __name__ == "__main__":
    unittest.main()
