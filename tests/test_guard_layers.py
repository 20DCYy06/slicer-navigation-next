from pathlib import Path
import sys
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/slicer_base/src"))

from slicer_base import motion_guard


POSE = (0., 0., 0.)
CRUISE = (.8, 0.)
MOVING = (.8, 0., 0.)
ZERO = (0., 0.)


def grid_with_obstacle(x=None, y=0., value=100, width=105):
    grid = dict(origin=(-2., -2., 0.), width=width, height=100, resolution=.04,
                data=[0] * (width * 100))
    if x is not None:
        col, row = round((x + 2.) / .04), round((y + 2.) / .04)
        grid["data"][row * width + col] = value
    return grid


class GuardLayersTest(unittest.TestCase):
    def setUp(self):
        profile = ROOT / "src/slicer_bringup/config/motion_c30d_v110_field.yaml"
        self.settings = yaml.safe_load(profile.read_text())

    @property
    def guard(self):
        if not hasattr(self, "_guard"):
            self._guard = motion_guard.MotionGuard(motion_guard.MotionLimits(self.settings))
        return self._guard

    def command(self, grid, stamp=1, requested=CRUISE, previous=CRUISE, observed=MOVING, dt=.05):
        return self.guard.command(requested, previous, dt, POSE, observed, grid, stamp)

    def test_motion_profiles_share_the_measured_footprint(self):
        config = ROOT / "src/slicer_bringup/config"
        expected = ((-.165, -.160), (.115, -.160), (.115, .160), (-.165, .160))
        for profile in sorted(config.glob("motion*.yaml")):
            with self.subTest(profile=profile.name):
                limits = motion_guard.MotionLimits(yaml.safe_load(profile.read_text()))
                self.assertEqual(limits.footprint, expected)

    def test_field_navigation_clearance_descends_from_body_edge(self):
        nav = ROOT / "src/slicer_navigation/config"
        maps = yaml.safe_load((nav / "costmaps.yaml").read_text())
        planners = yaml.safe_load((nav / "planner.yaml").read_text())
        global_map, local_map = maps["global_costmap"], maps["local_costmap"]
        global_limits = planners["GlobalPlanner"]["continuity_cost"]
        limits = motion_guard.MotionLimits(self.settings)
        self.assertEqual(global_map["footprint_padding"], .04)
        self.assertEqual(local_map["footprint_padding"], .03)
        local_minimum = planners["DWAPlannerROS"]["min_obstacle_dist"]
        self.assertTrue(.22 <= local_minimum <= .25)
        self.assertGreater(global_limits["min_body_clearance_m"], local_minimum)
        self.assertGreater(local_minimum, limits.guard_release_distance_m)
        self.assertTrue(.12 <= limits.guard_hard_stop_m <= .15)
        self.assertAlmostEqual(limits.guard_release_distance_m - limits.guard_hard_stop_m, .04)
        self.assertEqual(limits.guard_soft_stop_m, .25)
        global_radius = global_map["inflation_layer"]["inflation_radius"]
        local_radius = local_map["inflation_layer"]["inflation_radius"]
        self.assertTrue(.40 <= global_radius <= .45)
        self.assertEqual(global_limits["obstacle_soft_radius_m"], global_radius)
        self.assertEqual(local_radius, .35)
        self.assertGreater(global_radius, local_radius)
        self.assertGreater(local_radius, limits.guard_soft_stop_m)

    def test_clearance_hysteresis_persists_across_zero_and_stale_samples(self):
        fixed = {"requested": (.08, 0.), "previous": ZERO, "observed": (0., 0., 0.)}
        self.assertGreater(self.command(grid_with_obstacle(.28), **fixed)[0][0], 0.)
        self.assertEqual(self.command(grid_with_obstacle(.24), stamp=2, **fixed)[0], ZERO)
        self.guard.reset()  # Mux releases its source when both velocities are zero.
        self.command(None, stamp=None, **fixed)
        self.assertTrue(self.command(grid_with_obstacle(.28), stamp=3, **fixed)[1]
                        .startswith("HARD_STOP "))
        self.assertGreater(self.command(grid_with_obstacle(.32), stamp=4, **fixed)[0][0], 0.)

    def test_v110_lookahead_includes_reaction_and_soft_clearance(self):
        limits = motion_guard.MotionLimits(self.settings)
        self.assertAlmostEqual(limits.guard_lookahead(.8), 1.5166667)
        self.assertAlmostEqual(limits.guard_lookahead(.0), .25)

    def test_unknown_and_map_edge_report_first_along_arc_collision(self):
        footprint = motion_guard.MotionLimits(self.settings).footprint
        for grid in (grid_with_obstacle(1.2, value=-1), grid_with_obstacle(width=80)):
            with self.subTest(grid_width=grid["width"]):
                time = motion_guard.swept_collision_time(POSE, .8, 0., footprint, grid, 2.)
                self.assertAlmostEqual(time * .8, 1.085, delta=.001)
                self.assertTrue(motion_guard.swept_clear(POSE, -.4, 0., footprint, grid, 1.))

    def test_lookahead_measures_distance_along_curved_motion(self):
        footprint = motion_guard.MotionLimits(self.settings).footprint
        grid = grid_with_obstacle(.44, .44)
        time = motion_guard.swept_collision_time(POSE, .4, .8, footprint, grid, 2.)
        self.assertTrue(motion_guard.swept_clear(POSE, .4, 0., footprint, grid, 2.))
        self.assertAlmostEqual(time * .4, .59, delta=.02)

    def test_third_distinct_soft_frame_starts_ramp(self):
        grid = grid_with_obstacle(1.2)
        for stamp in (100, 100, 101, 101):
            self.assertEqual(self.command(grid, stamp=stamp), (CRUISE, ""))
        velocity, reason = self.command(grid, stamp=102)
        self.assertAlmostEqual(velocity[0], .785)
        self.assertEqual(velocity[1], 0.)
        self.assertTrue(reason.startswith("SOFT_CAP "))
        self.assertIn("d_free=1.085 m", reason)
        self.assertIn("cap=0.637 m/s", reason)

        for stamp in range(103, 127):
            velocity, _ = self.command(grid, stamp=stamp, previous=velocity,
                                       observed=(velocity[0], 0., 0.))
        self.assertAlmostEqual(velocity[0], .637, delta=.001)

    def test_clear_frame_breaks_soft_confirmation(self):
        grid = grid_with_obstacle(1.2)
        for stamp in range(100, 102):
            self.assertEqual(self.command(grid, stamp=stamp), (CRUISE, ""))
        self.assertEqual(self.command(grid_with_obstacle(), stamp=102), (CRUISE, ""))
        for stamp in range(103, 105):
            self.assertEqual(self.command(grid, stamp=stamp), (CRUISE, ""))
        self.assertTrue(self.command(grid, stamp=105)[1].startswith("SOFT_CAP "))

    def test_legacy_profile_defaults_to_two_frames(self):
        for key in ("soft_decel_mps2", "guard_reaction_sec", "guard_hard_stop_m",
                    "guard_soft_frames", "guard_soft_stop_m", "normal_decel_mps2",
                    "guard_release_margin_m"):
            self.settings.pop(key, None)
        grid = grid_with_obstacle(1.2)
        self.assertEqual(self.command(grid, stamp=1), (CRUISE, ""))
        self.assertLess(self.command(grid, stamp=2)[0][0], .8)


    def test_close_hit_hard_stops_even_with_stationary_odometry(self):
        output, reason = self.command(grid_with_obstacle(.24), previous=ZERO, observed=(0., 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))
        self.assertIn("d_free=0.125 m", reason)

    def test_actual_speed_outside_physical_braking_budget_hard_stops_one_frame(self):
        grid = grid_with_obstacle(1.00)
        output, reason = self.command(grid)
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))
        self.assertIn("cap=0.000 m/s", reason)

    def test_transient_high_request_at_low_speed_does_not_hard_stop(self):
        grid = grid_with_obstacle(.84)
        output, reason = self.command(grid, previous=(.1, 0.), observed=(.1, 0., 0.))
        self.assertGreater(output[0], 0.)
        self.assertLessEqual(output[0], .1225 + 1e-12)
        self.assertFalse(reason.startswith("HARD_STOP "))

    def test_previous_high_output_cannot_command_unsafe_speed_at_low_actual_speed(self):
        grid = grid_with_obstacle(.84)
        output, reason = self.command(grid, observed=(.1, 0., 0.))
        self.assertAlmostEqual(output[0], .703, delta=.001)
        self.assertTrue(reason.startswith("SOFT_CAP "))

    def test_rotation_sweeps_footprint_before_publishing_angular_motion(self):
        grid = grid_with_obstacle(.12, .16)
        output, reason = self.command(grid, requested=(0., .45),
                                      previous=ZERO, observed=(0., 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))

    def test_rotation_requires_edge_clearance_to_release(self):
        inputs = {"requested": (0., .45), "previous": ZERO, "observed": (0., 0., 0.)}
        self.assertEqual(self.command(grid_with_obstacle(.12, .24), **inputs)[0], ZERO)
        self.assertEqual(self.command(grid_with_obstacle(.12, .36), stamp=2, **inputs)[0], ZERO)
        self.assertGreater(self.command(grid_with_obstacle(.12, .44), stamp=3, **inputs)[0][1], 0.)

    def test_fresh_lower_and_zero_requests_follow_normal_deceleration(self):
        for requested in ((.35, 0.), ZERO, (-.3, 0.)):
            with self.subTest(requested=requested):
                output, reason = self.command(grid_with_obstacle(), requested=requested)
                self.assertAlmostEqual(output[0], .765)
                self.assertEqual(reason, "")

    def test_zero_request_while_moving_still_checks_hard_clearance(self):
        output, reason = self.command(grid_with_obstacle(.60), requested=ZERO)
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))

    def test_stale_input_stops_immediately_and_drops_pending_soft_confirmation(self):
        grid = grid_with_obstacle(1.2)
        self.assertEqual(self.command(grid, stamp=1), (CRUISE, ""))
        output, reason = self.command(None, stamp=None)
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP SENSOR_STALE "))
        self.assertEqual(self.command(grid, stamp=2), (CRUISE, ""))

    def test_very_small_finite_translation_has_a_bounded_sweep(self):
        tiny = (5e-324, 0.)
        output, reason = self.command(grid_with_obstacle(), requested=tiny,
                                      previous=ZERO, observed=(0., 0., 0.))
        self.assertEqual(output, tiny)
        self.assertEqual(reason, "")
