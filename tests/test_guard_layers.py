import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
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
        self.field_settings = yaml.safe_load(profile.read_text())
        # The braking and sensor fixtures exercise the original 0.8 m/s cruise.
        self.settings = {**self.field_settings, "max_linear_mps": CRUISE[0],
                         "linear_braking_mps2": .45, "wheel_speed_limit_mps": 0.}

    @property
    def guard(self):
        if not hasattr(self, "_guard"):
            self._guard = motion_guard.MotionGuard(motion_guard.MotionLimits(self.settings))
        return self._guard

    def command(self, grid, stamp=1, requested=CRUISE, previous=CRUISE, observed=MOVING, dt=.05):
        return self.guard.command(requested, previous, dt, POSE, observed, grid, stamp)

    def test_motion_profiles_share_the_measured_footprint(self):
        config = ROOT / "src/slicer_bringup/config"
        expected = ((-.165, -.180), (.115, -.180), (.115, .180), (-.165, .180))
        for profile in sorted(config.glob("motion*.yaml")):
            with self.subTest(profile=profile.name):
                limits = motion_guard.MotionLimits(yaml.safe_load(profile.read_text()))
                self.assertEqual(limits.footprint, expected)

    def test_field_navigation_keeps_map_padding_and_scheme1_teb_clearance(self):
        nav = ROOT / "src/slicer_navigation/config"
        maps = yaml.safe_load((nav / "costmaps.yaml").read_text())
        planners = yaml.safe_load((nav / "planner.yaml").read_text())
        global_map, local_map = maps["global_costmap"], maps["local_costmap"]
        self.assertEqual(global_map["footprint_padding"], .04)
        self.assertEqual(local_map["footprint_padding"], .03)
        self.assertEqual(planners["base_local_planner"], "slicer_navigation/TebLocalPlannerROS")
        teb = planners["TebLocalPlannerROS"]
        self.assertEqual(teb["min_obstacle_dist"], .15)
        self.assertEqual(teb["inflation_dist"], .32)
        self.assertEqual(teb["max_global_plan_lookahead_dist"], 2.4)
        global_radius = global_map["inflation_layer"]["inflation_radius"]
        local_radius = local_map["inflation_layer"]["inflation_radius"]
        # Noetic rounds up. 0.32 m on this map charged a fourth 10 cm ring.
        self.assertEqual(global_map["resolution"], .10)
        self.assertEqual(math.ceil(global_radius / global_map["resolution"]), 3)
        self.assertEqual(global_radius, .30)
        self.assertEqual(local_radius, .28)
        self.assertEqual(global_map["inflation_layer"]["cost_scaling_factor"], 8.)
        self.assertEqual(local_map["inflation_layer"]["cost_scaling_factor"], 8.)
        self.assertEqual(planners["GlobalPlanner"]["neutral_cost"], 50)
        self.assertEqual(planners["GlobalPlanner"]["cost_factor"], 1.)
        self.assertGreater(global_radius, local_radius)

    def test_local_no_returns_cannot_erase_measured_obstacles(self):
        nav = ROOT / "src/slicer_navigation/config"
        local = yaml.safe_load((nav / "costmaps.yaml").read_text())["local_costmap"]
        layers = [plugin["name"] for plugin in local["plugins"]]
        self.assertIn("visibility", layers)
        self.assertLess(layers.index("visibility"), layers.index("obstacle_layer"))
        self.assertTrue(local["track_unknown_space"])
        visible, measured = local["visibility"]["scan"], local["obstacle_layer"]
        self.assertFalse(visible["marking"])
        self.assertEqual(measured["combination_method"], 1)  # maximum
        self.assertFalse(measured["footprint_clearing_enabled"])
        self.assertFalse(measured["scan"]["inf_is_valid"])
        self.assertTrue(measured["scan"]["marking"] and measured["scan"]["clearing"])
        self.assertEqual(visible["topic"], measured["scan"]["topic"])

    def test_v110_braking_distance_includes_reaction(self):
        limits = motion_guard.MotionLimits(self.settings)
        self.assertAlmostEqual(limits.braking_distance(.8), .9111111)

    def test_only_a_fully_observed_empty_sweep_can_skip_polygon_checks(self):
        grid = grid_with_obstacle()
        cells = np.zeros((grid['height'], grid['width']), dtype='i1')
        grid.update(data=memoryview(cells.ravel()), unsigned=cells.view('u1'))
        with patch.object(motion_guard, '_footprint_blockage',
                          wraps=motion_guard._footprint_blockage) as narrow:
            self.assertEqual(self.command(grid), (CRUISE, ""))
            narrow.assert_not_called()
            # Beyond the initial pose, inside the braking sweep.
            for value in (-1, 100):
                cells[50, 71] = value
                self.assertEqual(self.command(grid)[0], ZERO)
            # The enclosing disk reaches farther sideways than the body.
            cells[50, 71], cells[55, 71] = 0, 100
            self.assertEqual(self.command(grid), (CRUISE, ""))
            narrow.assert_called()

    def test_field_sweep_includes_measured_coast_and_command_delay(self):
        # The old sweep at 0.456 m/s left less than a millimetre beyond
        # the recorded 0.368 m coast. Test a wall beyond that short sweep.
        guard = motion_guard.MotionGuard(motion_guard.MotionLimits(self.field_settings))
        def cruise(x):
            return guard.command((.45, 0.), (.45, 0.), .05, POSE, (.456, 0., 0.),
                                 grid_with_obstacle(x), 1)
        self.assertEqual(cruise(.54)[0], ZERO)
        self.assertEqual(cruise(.76), ((.45, 0.), ""))

    def test_field_cruise_limit_matches_teb_wheel_limit(self):
        nav = ROOT / "src/slicer_navigation/config/planner.yaml"
        planner = yaml.safe_load(nav.read_text())["TebLocalPlannerROS"]
        limits = motion_guard.MotionLimits(self.field_settings)
        self.assertEqual(limits.clip(CRUISE), (.55, 0.))
        self.assertEqual(limits.max_linear_mps, planner["wheel_speed_limit_mps"])
        self.assertEqual(limits.wheel_speed_limit_mps, planner["wheel_speed_limit_mps"])
        self.assertEqual(limits.wheel_turn_arm_m, planner["wheel_turn_arm_m"])
        self.assertEqual(limits.wheel_turn_slip_m_s, planner["wheel_turn_slip_m_s"])

    def test_ramp_stays_inside_wheel_envelope_when_leaving_straight_cruise(self):
        limits = motion_guard.MotionLimits(self.field_settings)
        for direction in (-1., 1.):
            with self.subTest(direction=direction):
                previous = (.55 * direction, 0.)
                self.assertEqual(limits.output(previous, previous, .05), previous)
                for _ in range(40):
                    output = limits.output((.55 * direction, direction), previous, .05)
                    self.assertLessEqual(abs(output[0]) + .16 * abs(output[1])
                                         + .32 * output[1] ** 2, .55 + 1e-12)
                    self.assertLessEqual(abs(output[0] - previous[0]), .70 * .05 + 1e-12)
                    self.assertLessEqual(abs(output[1] - previous[1]), 1. * .05 + 1e-12)
                    previous = output
                self.assertAlmostEqual(output[1] / output[0], 1. / .55)

    def test_shallow_turn_keeps_more_speed_without_relaxing_full_turn(self):
        limits = motion_guard.MotionLimits(self.field_settings)
        shallow = limits.output((.55, .25), (0., 0.), 10.)
        sharp = limits.output((.55, 1.), (0., 0.), 10.)
        self.assertGreater(shallow[0], .55 - .32 * shallow[1])
        self.assertLessEqual(sharp[0] + .32 * sharp[1], .55)
        self.assertAlmostEqual(shallow[1] / shallow[0], .25 / .55)

    def test_normal_braking_uses_independent_rates_when_wheel_envelope_allows(self):
        limits = motion_guard.MotionLimits(self.field_settings)
        output = limits.output((0., 0.), (.20, .90), .05)
        self.assertAlmostEqual(output[0], .165)
        self.assertAlmostEqual(output[1], .85)
        self.assertLessEqual(abs(output[0]) + .16 * abs(output[1])
                             + .32 * output[1] ** 2, .55)



    def test_measured_footprint_passes_eighty_centimeters_but_blocks_forty(self):
        footprint = motion_guard.MotionLimits(self.field_settings).footprint
        for width, expected in ((.80, True), (.40, False)):
            grid = dict(origin=(-1., -1., 0.), width=100, height=100, resolution=.05,
                        data=[0] * 10000)
            for row in range(100):
                y = -1. + (row + .5) * .05
                if abs(abs(y) - width / 2.) <= .025:
                    for col in range(20, 80):
                        grid["data"][row * 100 + col] = 100
            self.assertEqual(
                motion_guard.swept_clear((-.30, 0., 0.), .35, 0., footprint, grid, 2.),
                expected)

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

    def test_clearance_outside_braking_budget_does_not_limit_after_three_frames(self):
        grid = grid_with_obstacle(1.2)
        for stamp in (100, 100, 101, 101, 102, 103):
            self.assertEqual(self.command(grid, stamp=stamp), (CRUISE, ""))

    def test_legacy_soft_settings_do_not_restore_approach_cap(self):
        self.settings.update(soft_decel_mps2=.30, guard_soft_stop_m=.25, guard_soft_frames=2)
        grid = grid_with_obstacle(1.2)
        self.assertEqual(self.command(grid, stamp=1), (CRUISE, ""))
        self.assertEqual(self.command(grid, stamp=2), (CRUISE, ""))


    def test_close_hit_hard_stops_even_with_stationary_odometry(self):
        output, reason = self.command(grid_with_obstacle(.08), previous=ZERO, observed=(0., 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))
        self.assertIn("d_free=0.000 m", reason)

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
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))

    def test_rotation_sweeps_footprint_before_publishing_angular_motion(self):
        grid = dict(origin=(-.90, -.81, 0.), width=40, height=40, resolution=.05, data=[0]*1600)
        grid['data'][20 * 40 + 19] = 100  # x=[.05,.10], y=[.19,.24]
        output, reason = self.command(grid, requested=(0., .45),
                                      previous=(0., .45), observed=(0., 0., .45))
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))

    def test_yaw_braking_continues_after_linear_velocity_reaches_zero(self):
        self.settings['angular_acceleration_rps2'] = .20
        grid = dict(origin=(-.90, -.807, 0.), width=40, height=40, resolution=.05, data=[0]*1600)
        grid['data'][20 * 40 + 20] = 100  # x=[.10,.15], y=[.193,.243]
        trace = motion_guard.GuardTrace()
        output, _ = self.guard.command((.10, .20), (.10, .20), .05, POSE, (.10, 0., .20), grid, 1, trace)
        self.assertEqual(output, ZERO)
        self.assertEqual(trace.trigger, 'observed')
        sweep = trace.checks['observed']
        self.assertGreater(sweep.end, .30 + .10 / .45)
        self.assertAlmostEqual(sweep.stop_time_s, 1.30)

    def test_rotation_uses_only_footprint_and_recovers_on_a_clear_frame(self):
        inputs = {"requested": (0., .45), "previous": ZERO, "observed": (0., 0., 0.)}
        self.assertEqual(self.command(grid_with_obstacle(.08, .12), **inputs)[0], ZERO)
        self.assertGreater(self.command(grid_with_obstacle(.12, .24), stamp=2, **inputs)[0][1], 0.)

    def test_reversal_checks_braking_forward_then_checks_executable_reverse(self):
        rear = grid_with_obstacle(-.28)
        output, reason = self.command(rear, requested=(-.10, 0.), previous=(.10, 0.),
                                      observed=(.10, 0., 0.))
        self.assertAlmostEqual(output[0], .065)
        self.assertEqual(reason, "")
        output, reason = self.command(rear, requested=(-.40, 0.), previous=(-.40, 0.),
                                      observed=(-.40, 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertIn("observed", reason)

    def test_previous_velocity_is_checked_when_odometry_has_not_caught_up(self):
        output, reason = self.command(grid_with_obstacle(.12), requested=(-.08, 0.),
                                      previous=(.03, 0.), observed=(0., 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertIn("in_flight", reason)

    def test_executable_turn_while_still_translating_checks_the_transition(self):
        grid = dict(origin=(-.88956, -.81591, 0.), width=40, height=40,
                    resolution=.05, data=[0] * 1600)
        grid['data'][20 * 40 + 20] = 100
        output, reason = self.command(grid, requested=(0., .20), previous=(0., .15),
                                      observed=(.10, 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertIn("transition", reason)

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

    def test_stale_input_stops_immediately(self):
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
