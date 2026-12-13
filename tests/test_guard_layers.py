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
        self.field_settings = yaml.safe_load(profile.read_text())
        # The braking and sensor fixtures exercise the original 0.8 m/s cruise.
        self.settings = {**self.field_settings, "max_linear_mps": CRUISE[0], "wheel_speed_limit_mps": 0.}

    @property
    def guard(self):
        if not hasattr(self, "_guard"):
            self._guard = motion_guard.MotionGuard(motion_guard.MotionLimits(self.settings))
        return self._guard

    def command(self, grid, stamp=1, requested=CRUISE, previous=CRUISE, observed=MOVING, dt=.05):
        return self.guard.command(requested, previous, dt, POSE, observed, grid, stamp)

    def test_completed_braking_check_releases_its_map_without_cyclic_gc(self):
        import gc
        import weakref

        class Cells(list):
            pass

        grid = grid_with_obstacle()
        grid['data'] = Cells(grid['data'])
        cells = weakref.ref(grid['data'])
        if gc.isenabled():
            self.addCleanup(gc.enable)
            gc.disable()
        self.assertEqual(self.command(grid), (CRUISE, ''))
        del grid
        self.assertTrue(cells() is None, 'the sweep retained the observation')

    def test_legacy_motion_profiles_use_the_same_footprint(self):
        config = ROOT / "src/slicer_bringup/config"
        expected = ((-.165, -.160), (.115, -.160), (.115, .160), (-.165, .160))
        for profile in sorted(config.glob("motion*.yaml")):
            with self.subTest(profile=profile.name):
                limits = motion_guard.MotionLimits(yaml.safe_load(profile.read_text()))
                self.assertEqual(limits.footprint, expected)

    def test_field_navigation_keeps_map_padding_and_disables_extra_dwa_clearance(self):
        nav = ROOT / "src/slicer_navigation/config"
        maps = yaml.safe_load((nav / "costmaps.yaml").read_text())
        planners = yaml.safe_load((nav / "planner.yaml").read_text())
        global_map, local_map = maps["global_costmap"], maps["local_costmap"]
        self.assertEqual(global_map["footprint_padding"], .04)
        self.assertEqual(local_map["footprint_padding"], .03)
        self.assertNotIn("min_obstacle_dist", planners["DWAPlannerROS"])
        global_radius = global_map["inflation_layer"]["inflation_radius"]
        local_radius = local_map["inflation_layer"]["inflation_radius"]
        self.assertEqual(global_radius, .32)
        self.assertEqual(local_radius, .28)
        self.assertEqual(global_map["inflation_layer"]["cost_scaling_factor"], 8.)
        self.assertEqual(local_map["inflation_layer"]["cost_scaling_factor"], 8.)
        self.assertEqual(planners["GlobalPlanner"]["neutral_cost"], 50)
        self.assertEqual(planners["GlobalPlanner"]["cost_factor"], 1.)
        self.assertGreater(global_radius, local_radius)

    def test_v110_braking_distance_includes_reaction(self):
        limits = motion_guard.MotionLimits(self.settings)
        self.assertAlmostEqual(limits.braking_distance(.8), .9111111)

    def test_field_cruise_limit_matches_dwa_wheel_limit(self):
        nav = ROOT / "src/slicer_navigation/config/planner.yaml"
        planner = yaml.safe_load(nav.read_text())["DWAPlannerROS"]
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
        grid = dict(origin=(-.90, -.83, 0.), width=40, height=40, resolution=.05, data=[0]*1600)
        grid['data'][20 * 40 + 19] = 100  # x=[.05,.10], y=[.17,.22]
        output, reason = self.command(grid, requested=(0., .45),
                                      previous=(0., .45), observed=(0., 0., .45))
        self.assertEqual(output, ZERO)
        self.assertTrue(reason.startswith("HARD_STOP "))

    def test_yaw_braking_continues_after_linear_velocity_reaches_zero(self):
        self.settings['angular_acceleration_rps2'] = .20
        grid = dict(origin=(-.90, -.827, 0.), width=40, height=40, resolution=.05, data=[0]*1600)
        grid['data'][20 * 40 + 20] = 100  # x=[.10,.15], y=[.173,.223]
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
        grid = dict(origin=(-.88956, -.83591, 0.), width=40, height=40,
                    resolution=.05, data=[0] * 1600)
        grid['data'][20 * 40 + 20] = 100
        output, reason = self.command(grid, requested=(0., .20), previous=(0., .15),
                                      observed=(.10, 0., 0.))
        self.assertEqual(output, ZERO)
        self.assertIn("transition", reason)

    def test_indoor_rear_unknown_overlap_and_fractional_cell_entry(self):
        self.settings.update(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        self.assertEqual(tuple(self.settings['footprint'][0]), (-.175, -.18))
        grid = dict(origin=(-1.,-1.,0.), width=40, height=40, resolution=.05, data=[0]*1600)
        rear = 20*40+16  # [-.20,-.15] straddles the measured rear at -.175
        grid['data'][rear] = -1
        forward = dict(requested=(.12,0.),previous=ZERO,observed=(0.,0.,0.))
        self.assertGreater(self.command(grid, **forward)[0][0], 0.)
        backward = dict(forward, requested=(-.12,0.))
        out, reason = self.command(grid, **backward)
        self.assertEqual(out, ZERO)
        self.assertIn('unknown', reason)
        grid['data'][rear] = 100
        self.assertEqual(self.command(grid, **forward)[0], ZERO)
        self.assertIn('occupied', self.command(grid, **forward)[1])

    def test_arc_sweep_is_invariant_under_integer_window_shifts(self):
        # Two recorded arcs enter a small *new* part of a cell at the shared
        # edge of the initial footprint. Only the grid indices change here.
        self.settings.update(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        for pose, twist, dt, cell in [
                ((1.7746709395356108, -.31730502646051817, -2.366673859525136),
                 (.12, 0., -.012), .04607457700012668, (39, -7)),
                ((-.5495188121790393, -2.6039750858310513, -1.3737273813533228),
                 (.017, 0., .011), .03827716600017084, (-16, -50))]:
            for ox, oy in [(-101, -101), (-42, -80), (-100, -123), (cell[0]-100, cell[1]-100)]:
                grid = dict(origin=(ox*.05, oy*.05, 0.), width=200, height=200,
                            resolution=.05, data=[0]*40000)
                grid['data'][(cell[1]-oy)*200+cell[0]-ox] = -1
                with self.subTest(cell=cell, origin=(ox, oy)):
                    check = motion_guard._stopping_sweep(pose, twist, twist, self.guard.limits, grid, dt)
                    self.assertEqual(check.cause, 'unknown')

    def test_receding_side_during_turn_does_not_sweep_unknown(self):
        # A single hull between the front and back corners bridges over the inside of a turn.
        # The two poses place the exterior sliver beside the left rear and the right front.
        self.settings.update(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        grid = dict(origin=(-5.,-5.,0.), width=200, height=200, resolution=.05, data=[0]*40000)
        def check(pose, w):
            motion = (.02, 0., w)
            return motion_guard._stopping_sweep(pose, motion, motion, self.guard.limits, grid, .045).cause
        for pose, cell in [((.184585616, .06320465, .647411203), 102*200+100),
                           ((.28758335, .71250816, 1.84606684), 115*200+108)]:
            grid['data'][cell] = -1
            self.assertFalse(check(pose, .045))
            self.assertEqual(check(pose, -.045), 'unknown')
            grid['data'][cell] = 100
            self.assertEqual(check(pose, .045), 'occupied')
            grid['data'][cell] = 0

    def test_velocity_transition_can_touch_a_wall_between_samples(self):
        self.settings.update(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        # Linear change from +0.10 to -0.05 in .30 s. Peak displacement is .010 m
        # at .20 s, between two integration times. The wall starts at x=.11496.
        grid = dict(origin=(-.88504,-1.,0.), width=40, height=40, resolution=.05, data=[0]*1600)
        grid['data'][20*40+20] = 100
        stop = motion_guard._stopping_sweep(POSE, (.10,0.,0.), (-.05,0.,0.),
                                            self.guard.limits, grid, .05)
        self.assertAlmostEqual(stop.pose_at(.2)[0], .01)
        self.assertEqual(stop.cause, "occupied")

    def test_indoor_guard_checks_c30d_encoded_ramp(self):
        profile = yaml.safe_load((ROOT / 'research/mature_navigation/indoor/motion.yaml').read_text())
        grid = dict(origin=(-.8876, -1., 0.), width=40, height=40, resolution=.05, data=[0] * 1600)
        args = ((.12, 0.), ZERO, .05, POSE, (0., 0., 0.), grid, 1)
        check = motion_guard.MotionGuard(motion_guard.MotionLimits(profile)).command
        self.assertEqual(check(*args), ((.023, 0.), ''))
        # The first encoded ramp brakes just beyond x=.1124. The floating point
        # setpoint prior to C30D serialization would have stopped before it.
        grid['data'][20 * 40 + 20] = 100
        self.assertIn('occupied', check(*args)[1])
        profile['quantize_c30d_output'] = False
        floating, reason = motion_guard.MotionGuard(motion_guard.MotionLimits(profile)).command(*args)
        self.assertAlmostEqual(floating[0], .0225)
        self.assertEqual(reason, '')

    def test_local_free_evidence_requires_a_recent_unoccluded_exterior_observation(self):
        profile = yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text())
        near, inside, far = (20 * 40 + col for col in (16, 19, 5))
        blocker = 20 * 40 + 17
        for obstruction in (near, blocker):
            with self.subTest(obstruction=obstruction):
                memory = motion_guard.LocalFreeSpaceMemory(1., profile['footprint'])
                def sample(seq, updates):
                    cells = [-1]*1600
                    for index, value in updates.items():
                        cells[index] = value
                    t = 10.+.1*seq
                    grid = dict(origin=(-1.,-1.,0.), width=40, height=40, resolution=.05,
                                frame='map', sequence=seq, data=cells)
                    memory.observe(grid,t,t,(.06,0.),POSE)
                    view = memory.view(grid,t,t)
                    return grid['data'] if view is None else view
                # Just outside the front boundary remains in the near field.
                # On loss of the sector it cannot authorize continued travel.
                ahead = 20*40+23
                sample(1, {near:0, inside:0, far:0, ahead:0})
                view = sample(2, {})
                self.assertEqual((view[near], view[inside], view[far], view[near-1]), (0,-1,-1,-1))
                self.assertEqual(view[ahead], -1)
                view = sample(3, {obstruction:100})
                self.assertEqual(view[obstruction], 100)
                self.assertEqual(view[near], 100 if obstruction==near else -1)
                # Removing the blocker supplies no new evidence behind it.
                self.assertEqual(sample(4, {})[near], -1)
                self.assertEqual(sample(5, {near:0})[near], 0)
                self.assertEqual(sample(6, {})[near], 0)
                # The observation topic uses 50 for a withheld, unconfirmed
                # return. It invalidates older visibility without creating a hit.
                view = sample(7, {obstruction:50})
                self.assertEqual(view[obstruction], -1)
                self.assertEqual(view[near], -1)
                self.assertEqual(sample(8, {})[near], -1)
                self.assertEqual(sample(9, {near:0})[near], 0)
                self.assertEqual(sample(10, {})[near], 0)
                memory = motion_guard.LocalFreeSpaceMemory(0., profile['footprint'])
                self.assertEqual(sample(11, {near:0})[near], 0)
                self.assertEqual(sample(12, {})[near], -1)
                self.assertEqual(sample(13, {near:50})[near], -1)
                self.assertEqual(sample(14, {near:100})[near], 100)

    def test_rolling_memory_tracks_the_world_cell_and_intervening_observations(self):
        profile = yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text())
        memory = motion_guard.LocalFreeSpaceMemory(1., profile['footprint'])
        def sample(seq, shift=(0, 0), hit=None, stamp=None, alignment=POSE, yaw=0.):
            dx, dy = shift
            origin = (-1.+.05*dx, -1.+.05*dy, yaw)
            data = [-1]*1600
            # Same physical square at x=[-.20,-.15], y=[0,.05].
            target = (20-int(dy))*40 + 16-int(dx)
            if hit:
                offset, value = hit
                data[target+offset] = value
            grid = dict(origin=origin, width=40, height=40, resolution=.05,
                        frame='map', sequence=seq, data=data)
            t = 10.+.1*seq if stamp is None else stamp
            memory.observe(grid, t, t, (.06,0.), POSE, alignment)
            return memory.view(grid, t, t), target

        sample(1, hit=(0, 0))
        view, k = sample(2, (2,-3))
        self.assertEqual(view[k], 0)
        self.assertEqual(view[20*40+16], -1)  # old array index, different place
        self.assertFalse(view.valid_at(11.11, 11.11))
        for obstruction in (100, 50):
            with self.subTest(obstruction=obstruction):
                memory.clear()
                sample(1, hit=(0, 0))
                view, k = sample(2, (2,-3), hit=(1, obstruction))
                self.assertEqual(view[k+1], 100 if obstruction==100 else -1)
                self.assertEqual(view[k], -1)
                view, k = sample(3, (-3,2))
                self.assertEqual(view[k], -1)
        for change in [dict(shift=(1.2,0)), dict(yaw=.1), dict(stamp=11.11),
                       dict(alignment=(.06,0.,0.))]:
            with self.subTest(change=change):
                memory.clear()
                sample(1, hit=(0, 0))
                view, k = sample(2, **change)
                self.assertEqual(view[k], -1)

    def test_indoor_unknown_front_and_unseen_rotation_corner_stop(self):
        self.settings.update(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        grid = dict(origin=(-1.,-1.,0.), width=40, height=40, resolution=.05, data=[0]*1600)
        command = dict(requested=(.12,0.), previous=ZERO, observed=(0.,0.,0.))
        grid['data'][20*40+22] = -1  # front at x=.105 shares this cell with new space
        self.assertIn('unknown', self.command(grid, **command)[1])
        grid['data'][20*40+22] = 0
        grid['data'][16*40+16] = -1  # rear corner swings into the hidden portion
        self.assertIn('unknown', self.command(grid, **dict(command,requested=(0.,.35)))[1])

    def test_corner_arc_between_clear_endpoints_hits_an_occupied_cell(self):
        import math
        footprint = [(-.175,-.18), (.105,-.18), (.105,.18), (-.175,.18)]
        peak = math.atan2(.18, -.175)
        # This column starts less than 1 mm short of the rear corner's maximum reach.
        grid = dict(origin=(-.5, -.5, 0.), width=1000, height=1000, resolution=.001,
                    data=bytearray(1000000))
        grid['data'][500*1000 + 750] = 100
        pose_at = lambda t: (0.,0.,peak + .2*(t-.5))
        self.assertTrue(all(motion_guard.footprint_clear(pose_at(t), footprint, grid) for t in (0.,1.)))
        time, cause, _ = motion_guard._first_collision(pose_at, footprint, grid, 1., 1)
        self.assertEqual(cause, 'occupied')
        self.assertLess(time, .5)

    def test_indoor_braking_sweep_exceeds_next_command_step(self):
        self.settings.update(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        grid = dict(origin=(-1.,-1.,0.), width=40, height=40, resolution=.05, data=[0]*1600)
        grid['data'][20*40+23] = -1  # beyond front + .12*.05, within stopping distance
        output, reason = self.command(grid, requested=ZERO, previous=(.12,0.), observed=(.12,0.,0.))
        self.assertEqual(output, ZERO)
        self.assertIn('unknown', reason)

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
