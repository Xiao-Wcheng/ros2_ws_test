"""Check physical segment gating and rectangular detours without ROS or a PLC."""

import math
import unittest

from rebar_coverage.path_executor import motion_step_to_commands
from rebar_coverage.path_generator import MotionStep
from rebar_navigation.geometry import FootprintBounds, obstacle_in_swept_corridor
from rebar_navigation.stepped_motion import SteppedMotionController
from rebar_navigation.scan_geometry import swept_frontier_observed


FOOTPRINT = FootprintBounds(-0.3379, 0.7447, -0.3325, 0.3325)


def route(direction='+Y', distance=1.5):
    return [MotionStep(direction, distance, 0.05, 0.0,
                       distance if direction == '+Y' else -distance)]


def box_hits(position, box):
    """Raycast one opaque box at 0.25 degrees, retaining only the visible face."""
    x, y = position
    xmin, xmax, ymin, ymax = box
    hits = []
    for index in range(1440):
        angle = index * math.pi / 720.0
        dx, dy = math.cos(angle), math.sin(angle)
        distances = []
        if abs(dx) > 1e-10:
            for edge in (xmin, xmax):
                distance = (edge - x) / dx
                hit_y = y + distance * dy
                if distance > 0 and ymin <= hit_y <= ymax:
                    distances.append(distance)
        if abs(dy) > 1e-10:
            for edge in (ymin, ymax):
                distance = (edge - y) / dy
                hit_x = x + distance * dx
                if distance > 0 and xmin <= hit_x <= xmax:
                    distances.append(distance)
        if distances:
            distance = min(distances)
            hits.append((distance * dx, distance * dy))
    return hits


def solid_box_points(box):
    xmin, xmax, ymin, ymax = box
    return [(xmin + (xmax - xmin) * ix / 30,
             ymin + (ymax - ymin) * iy / 30)
            for ix in range(31) for iy in range(31)]


class SteppedMotionTests(unittest.TestCase):
    def frontier(self, ranges, direction='+Y', distance=1.5):
        return swept_frontier_observed(ranges=ranges, angle_min=-math.pi,
            angle_increment=math.pi/360, range_min=0.12, range_max=8.,
            laser_x_m=-0.14, laser_y_m=0., laser_yaw_rad=math.pi,
            direction=direction, distance_m=distance,
            footprint=FOOTPRINT.expanded(0.1))

    def test_complete_frontier_observation_allows_each_axis(self):
        for direction in ('+X', '-X', '+Y', '-Y'):
            self.assertTrue(self.frontier([5.]*720, direction))

    def test_masked_corner_cannot_authorize_longitudinal_segment(self):
        ranges = [5.]*720
        # Base +X +/-30 degrees: the +Y centerline remains visible, but the
        # long body's right forward corner has no observation.
        for index in list(range(61)) + list(range(660, 720)):
            ranges[index] = math.nan
        self.assertFalse(self.frontier(ranges))

    def test_unobserved_opposite_side_does_not_block_frontier(self):
        ranges = [5.]*720
        # Base -Y +/-20 degrees is behind a +Y segment.
        for index in range(500, 581):
            ranges[index] = math.nan
        self.assertTrue(self.frontier(ranges))

    def test_nearer_surface_does_not_prove_space_behind_it_is_clear(self):
        ranges = [5.]*720
        ranges[180] = 0.30  # base +Y, in front of laser but short of new strip
        self.assertFalse(self.frontier(ranges))

    def test_partial_scan_cannot_prove_whole_frontier(self):
        self.assertFalse(self.frontier([5.]*100))

    def test_completion_is_the_only_way_to_advance_or_reissue(self):
        controller = SteppedMotionController(route(), FOOTPRINT)
        segment = controller.next_segment([])
        self.assertEqual(segment.distance_m, 1.5)
        self.assertEqual(controller.position, (0.0, 0.0))
        for _ in range(20):
            self.assertIsNone(controller.next_segment([]))
        self.assertTrue(controller.complete_segment())
        self.assertEqual(controller.position, (0.0, 1.5))
        self.assertFalse(controller.complete_segment())
        self.assertTrue(controller.completed)
        self.assertIsNone(controller.next_segment([]))

    def test_pause_waits_for_current_segment_and_blocks_the_next(self):
        steps = route() + [MotionStep('+X', 0.45, 0.05, 0.45, 1.5, 3)]
        controller = SteppedMotionController(steps, FOOTPRINT)
        controller.next_segment([])
        controller.pause()
        self.assertIsNotNone(controller.active_segment)
        controller.complete_segment()
        self.assertEqual(controller.state, 'PAUSED')
        self.assertIsNone(controller.next_segment([]))
        controller.resume()
        self.assertIsNotNone(controller.next_segment([]))

    def test_original_lateral_route_is_integer_and_waits_if_blocked(self):
        step = MotionStep('+X', 0.45, 0.05, 0.45, 0.0, 3)
        controller = SteppedMotionController([step], FOOTPRINT)
        # The first root would be free, but the complete three-root sweep is not.
        self.assertIsNone(controller.next_segment([(1.10, 0.0)]))
        segment = controller.next_segment([])
        self.assertEqual(segment.rebar_count, 3)
        self.assertAlmostEqual(segment.distance_m, 0.45)
        self.assertEqual(motion_step_to_commands(segment)[0], (13, 3.0))
        controller.complete_segment()
        self.assertTrue(controller.completed)

    def test_lateral_fraction_is_rejected_in_the_source_route(self):
        with self.assertRaises(ValueError):
            SteppedMotionController(
                [MotionStep('+X', 0.20, 0.05, 0.20, 0.0)], FOOTPRINT
            )

    def test_unobserved_directions_never_dispatch(self):
        controller = SteppedMotionController(route(), FOOTPRINT)
        self.assertIsNone(controller.next_segment([], blocked_directions=['+Y']))
        hits = [(0.1, 0.46), (0.2, 0.46)]
        self.assertIsNone(controller.next_segment(hits, blocked_directions=['-X', '+X']))
        segment = controller.next_segment(hits, blocked_directions=['-X'])
        self.assertEqual(segment.direction, '+X')
        controller.complete_segment()
        # Side commitment must not flip to -X when +X becomes unobserved.
        self.assertIsNone(controller.next_segment(hits, blocked_directions=['+X', '+Y']))
        self.assertEqual(controller.detour_side, '+X')

    def test_obstacle_in_body_margin_prevents_any_segment(self):
        controller = SteppedMotionController(route(), FOOTPRINT)
        self.assertIsNone(controller.next_segment([(0.0, 0.39)]))

    def test_initial_side_batch_checks_its_full_sweep_and_tries_other_side(self):
        box = (-0.10, 0.10, 0.75, 0.95)
        hits = box_hits((0.0, 0.0), box)
        controller = SteppedMotionController(route(), FOOTPRINT)
        first = controller.next_segment(hits)
        self.assertEqual(first.direction, '+X')
        self.assertEqual(first.rebar_count, 4)
        self.assertAlmostEqual(first.distance_m, 0.60)

        controller = SteppedMotionController(route(), FOOTPRINT)
        # +X is clear for 150 mm, but a full 600 mm movement reaches this hit.
        first = controller.next_segment(hits + [(1.20, 0.0)])
        self.assertEqual(first.direction, '-X')
        self.assertEqual(first.rebar_count, 7)

        checked = []
        def check(direction, distance):
            checked.append((direction, distance))
            return direction != '+X' or distance <= 0.20
        controller = SteppedMotionController(route(), FOOTPRINT)
        first = controller.next_segment(hits, motion_check=check)
        self.assertEqual(first.direction, '-X')
        self.assertIn(('+X', 0.60), checked)
        self.assertIn(('-X', 1.05), checked)

    def test_unclear_forward_lane_adds_one_root_then_checks_again(self):
        box = (-0.10, 0.10, 0.75, 0.95)
        controller = SteppedMotionController(route(), FOOTPRINT)
        first = controller.next_segment(box_hits(controller.position, box))
        self.assertEqual(first.rebar_count, 4)
        controller.complete_segment()
        calls = []
        def hidden_frontier(direction, distance):
            calls.append((direction, distance))
            return direction != '+Y'
        extra = controller.next_segment(
            box_hits(controller.position, box), motion_check=hidden_frontier,
        )
        self.assertEqual(extra.direction, '+X')
        self.assertEqual(extra.rebar_count, 1)
        self.assertAlmostEqual(extra.distance_m, 0.15)
        self.assertTrue(any(d == '+Y' and length > 1 for d, length in calls))
        self.assertIsNone(controller.next_segment([]))
        controller.complete_segment()
        forward = controller.next_segment(box_hits(controller.position, box))
        self.assertEqual(forward.direction, '+Y')
        self.assertGreater(forward.distance_m, 1.0)
        self.assertEqual(controller.detour_side, '+X')

    def test_full_longitudinal_leg_can_be_rejected_by_scan_visibility(self):
        controller = SteppedMotionController(route(), FOOTPRINT)
        calls = []
        def partial_scan(direction, distance):
            calls.append((direction, distance))
            return distance <= 0.4
        self.assertIsNone(controller.next_segment([], motion_check=partial_scan))
        self.assertIn(('+Y', 1.5), calls)
        self.assertEqual(controller.position, (0.0, 0.0))
        self.assertIsNone(controller.active_segment)

    def test_static_box_bypass_rejoins_route_with_visible_faces_only(self):
        for direction, box in (
            ('+Y', (0.10, 0.50, 0.80, 1.10)),
            ('-Y', (0.10, 0.50, -1.10, -0.80)),
            # Hidden depth exceeds the initial 30 cm estimate; return sweeps
            # must use a new boundary-derived forward leg to clear the box.
            ('+Y', (0.10, 0.50, 0.65, 1.35)),
        ):
            with self.subTest(direction=direction, box=box):
                controller = SteppedMotionController(
                    route(direction, 2.0), FOOTPRINT,
                    lateral_speed_m_s=0.04,
                )
                world_solid = solid_box_points(box)
                lateral_directions = []
                segments = []
                for _ in range(12):
                    if controller.completed:
                        break
                    before = controller.position
                    segment = controller.next_segment(box_hits(before, box))
                    self.assertIsNotNone(segment, controller.message)
                    self.assertFalse(obstacle_in_swept_corridor(
                        world_solid, before[0], before[1], segment.direction,
                        segment.distance_m, FOOTPRINT,
                    ), 'Dispatched segment crosses the actual opaque box')
                    if segment.direction.endswith('X'):
                        lateral_directions.append(segment.direction)
                        self.assertGreaterEqual(segment.rebar_count, 1)
                        self.assertEqual(segment.rebar_count, int(segment.rebar_count))
                        self.assertAlmostEqual(segment.distance_m, segment.rebar_count * 0.15)
                    segments.append(segment)
                    controller.complete_segment()
                self.assertTrue(controller.completed)
                self.assertAlmostEqual(controller.position[0], 0.0)
                self.assertAlmostEqual(controller.position[1], 2.0 if direction == '+Y' else -2.0)
                self.assertIn('-X', lateral_directions)
                self.assertIn('+X', lateral_directions)
                self.assertGreater(segments[0].rebar_count, 1)
                self.assertTrue(any(s.direction.endswith('Y') and s.distance_m > 0.5 for s in segments))
                self.assertLessEqual(len(segments), 6)
                # One committed departure direction, then one return direction.
                first_return = lateral_directions.index('+X')
                self.assertTrue(all(d == '+X' for d in lateral_directions[first_return:]))

    def test_full_return_batch_is_rechecked_before_dispatch(self):
        controller = SteppedMotionController(route(distance=2.0), FOOTPRINT)
        box = (-0.10, 0.10, 0.75, 0.95)
        controller.next_segment(box_hits(controller.position, box))
        controller.complete_segment()
        forward = controller.next_segment(box_hits(controller.position, box))
        self.assertEqual(forward.direction, '+Y')
        controller.complete_segment()
        self.assertNotAlmostEqual(controller.position[0], 0.0)
        checked = []
        def unavailable_return(direction, distance):
            checked.append((direction, distance))
            return direction != '-X'
        segment = controller.next_segment(
            box_hits(controller.position, box), motion_check=unavailable_return,
        )
        self.assertIsNone(segment)
        self.assertEqual(controller.state, 'WAITING')
        self.assertIn(('-X', 0.60), checked)
        segment = controller.next_segment(box_hits(controller.position, box))
        self.assertEqual(segment.direction, '-X')
        self.assertEqual(segment.rebar_count, 4)
        controller.complete_segment()
        self.assertAlmostEqual(controller.position[0], 0.0)


if __name__ == '__main__':
    unittest.main()
