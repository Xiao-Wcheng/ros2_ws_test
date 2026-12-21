"""Execute the existing coverage route one uninterruptible PLC segment at a time.

Positions here are commanded/PLC-completed distances, not measured odometry.
The ROS wrapper must supply a fresh scan and check measured pose before asking
for another segment.  A pause prevents the NEXT segment; it cannot stop one
that the PLC has already accepted.
"""

from math import ceil, isfinite
from typing import Callable, Iterable, Optional, Sequence, Tuple

from rebar_coverage.path_generator import MotionStep
from robot_navigation.boundary_detour import (
    build_boundary_detour_candidates,
    find_blocking_obstacle_bounds,
)
from robot_navigation.detour_planner import AxisSegment
from robot_navigation.geometry import (
    FootprintBounds,
    directional_obstacle_clearance,
)

Point2D = Tuple[float, float]
_EPS = 1e-8


class SteppedMotionController:
    """Run planned static-obstacle legs, with integer X batches and feedback."""

    def __init__(
        self,
        steps: Sequence[MotionStep],
        footprint: FootprintBounds,
        rebar_pitch_m: float = 0.15,
        clearance_m: float = 0.10,
        hidden_extent_m: float = 0.30,
        lateral_speed_m_s: Optional[float] = None,
        pause_before_detour: bool = False,
        bypass_direction: str = '', 
        allow_detour_past_endpoint: bool = False,
    ) -> None:
        if not isfinite(rebar_pitch_m) or rebar_pitch_m <= 0:
            raise ValueError('rebar pitch must be positive')
        if any(not isfinite(v) or v < 0 for v in (clearance_m, hidden_extent_m)):
            raise ValueError('clearance and hidden extent must be non-negative')
        if bypass_direction not in ('', '+X', '-X'):
            raise ValueError('bypass_direction must be empty, +X or -X')
        self.bypass_direction = bypass_direction
        self.allow_detour_past_endpoint = allow_detour_past_endpoint
        self.detour_authorized = not pause_before_detour
        self.approach_dispatched = False
        self.awaiting_detour_resume = False
        self.steps = list(steps)
        self.footprint = footprint
        self.protected_footprint = footprint.expanded(clearance_m)
        self.rebar_pitch_m = rebar_pitch_m
        self.clearance_m = clearance_m
        self.hidden_extent_m = hidden_extent_m
        self.lateral_speed_m_s = (
            lateral_speed_m_s if lateral_speed_m_s is not None else
            next((s.speed_m_s for s in self.steps if s.direction.endswith('X')),
                 self.steps[0].speed_m_s if self.steps else 0.05)
        )
        if not isfinite(self.lateral_speed_m_s) or self.lateral_speed_m_s <= 0:
            raise ValueError('lateral speed must be positive')
        self.position: Point2D = (0.0, 0.0)
        self.step_index = 0
        self.phase = 'COVERAGE'
        self.state = 'READY' if self.steps else 'COMPLETED'
        self.message = ''
        self.active_segment: Optional[MotionStep] = None
        self.paused = False
        self.detour_side: Optional[str] = None
        self._route_x = 0.0
        self._side_target_x = 0.0
        self._pass_target_y = 0.0
        self._validate_route()

    @property
    def completed(self) -> bool:
        return self.step_index >= len(self.steps) and self.active_segment is None

    def detour_waypoints(self) -> Tuple[Point2D, ...]:
        """Read the remaining bypass plan without changing execution state.

        The first point is the PLC-confirmed nominal position. An in-flight
        segment's target comes next, followed by the pending bypass corners
        and original route target. Future legs are a preview: dispatch still
        requires the usual fresh-scan checks. No history or replanning is kept.
        """
        if self.phase == 'COVERAGE' or self.detour_side is None or self.completed:
            return ()

        points = [self.position]

        def append(point: Point2D) -> None:
            if any(abs(a - b) > _EPS for a, b in zip(points[-1], point)):
                points.append(point)

        if self.active_segment is not None:
            append((self.active_segment.target_x_m, self.active_segment.target_y_m))

        if self.phase == 'SIDESTEP':
            side_sign = 1.0 if self.detour_side == '+X' else -1.0
            # A supplemental root can end beyond the original batch target.
            # Never draw a retreat to that obsolete X coordinate.
            x, y = points[-1]
            if side_sign * (self._side_target_x - x) > _EPS:
                append((self._side_target_x, y))

        if self.phase in ('SIDESTEP', 'PASS'):
            x, y = points[-1]
            y_sign = 1.0 if self.steps[self.step_index].direction == '+Y' else -1.0
            if y_sign * (self._pass_target_y - y) > _EPS:
                append((x, self._pass_target_y))

        # In RETURN, a newly dispatched Y leg replaces the old pass corner;
        # points[-1] already contains that leg's farther longitudinal target.
        append((self._route_x, points[-1][1]))
        original = self.steps[self.step_index]
        append((original.target_x_m, original.target_y_m))
        return tuple(points)

    def _validate_route(self) -> None:
        start = (0.0, 0.0)
        for step in self.steps:
            if not all(isfinite(v) for v in (
                step.distance_m, step.speed_m_s, step.target_x_m, step.target_y_m
            )) or step.distance_m <= 0 or step.speed_m_s <= 0:
                raise ValueError('coverage steps need finite positive distance and speed')
            segment = AxisSegment(start, (step.target_x_m, step.target_y_m))
            if segment.direction != step.direction or abs(segment.length_m - step.distance_m) > _EPS:
                raise ValueError('coverage route must be continuous and axis-aligned from origin')
            if step.direction.endswith('X'):
                count = step.distance_m / self.rebar_pitch_m
                if abs(count - round(count)) > _EPS:
                    raise ValueError('coverage lateral distances must be whole rebar pitches')
            start = segment.end

    def pause(self) -> None:
        """Prevent further dispatch; an active PLC segment still must finish."""
        self.paused = True
        self.state = 'WAITING_FOR_FEEDBACK' if self.active_segment else 'PAUSED'
        self.message = 'Pause after the current PLC segment finishes.'

    def resume(self) -> None:
        if self.awaiting_detour_resume:
            self.detour_authorized = True
            self.awaiting_detour_resume = False
        self.paused = False
        self.state = 'WAITING_FOR_FEEDBACK' if self.active_segment else 'READY'
        self.message = ''

    def complete_segment(self) -> bool:
        """Advance only after the wrapper verifies the current PLC completion."""
        if self.active_segment is None:
            return False
        segment = self.active_segment
        self.position = (segment.target_x_m, segment.target_y_m)
        self.active_segment = None
        self._finish_reached_route_steps()
        self.state = 'COMPLETED' if self.completed else ('PAUSED' if self.paused else 'READY')
        self.message = ''
        return True

    def _finish_reached_route_steps(self) -> None:
        while self.step_index < len(self.steps):
            target = self.steps[self.step_index]
            if abs(self.position[0] - target.target_x_m) > _EPS or abs(self.position[1] - target.target_y_m) > _EPS:
                break
            self.step_index += 1
            self.phase = 'COVERAGE'
            self.detour_side = None

    def _is_clear(
        self, obstacles, direction: str, distance_m: float, blocked, motion_check,
    ) -> bool:
        if direction in blocked:
            return False
        clearance = directional_obstacle_clearance(
            obstacles, 0.0, 0.0, direction, self.protected_footprint
        )
        # Check the entire non-interruptible sweep, including the body margin.
        if clearance is not None and clearance <= distance_m + _EPS:
            return False
        return motion_check is None or bool(motion_check(direction, distance_m))

    def _dispatch(self, direction: str, distance_m: float) -> MotionStep:
        x, y = self.position
        if direction == '+X':
            x += distance_m
        elif direction == '-X':
            x -= distance_m
        elif direction == '+Y':
            y += distance_m
        else:
            y -= distance_m
        original = self.steps[self.step_index]
        lateral = direction.endswith('X')
        count = int(round(distance_m / self.rebar_pitch_m)) if lateral else 0
        if distance_m <= _EPS or (
            lateral and abs(distance_m - count * self.rebar_pitch_m) > _EPS
        ):
            raise ValueError('dispatch needs a positive distance and whole lateral roots')
        self.active_segment = MotionStep(
            direction=direction, distance_m=distance_m,
            speed_m_s=self.lateral_speed_m_s if lateral else original.speed_m_s,
            target_x_m=x, target_y_m=y, rebar_count=count,
        )
        self.state = 'WAITING_FOR_FEEDBACK'
        self.message = ''
        return self.active_segment

    def _wait(self, message: str) -> None:
        self.state = 'WAITING'
        self.message = message
        return None

    def _begin_detour(self, obstacles, blocked, motion_check) -> bool:
        original = self.steps[self.step_index]
        x, y = self.position
        route = AxisSegment((x, y), (original.target_x_m, original.target_y_m))
        world_points = tuple((px + x, py + y) for px, py in obstacles)
        bounds = find_blocking_obstacle_bounds(
            world_points, self.position, route, self.footprint,
            corridor_margin_m=self.clearance_m,
        )
        if bounds is None:
            return False
        candidates = build_boundary_detour_candidates(
            self.position, route, bounds, self.footprint,
            clearance_m=self.clearance_m, hidden_extent_m=self.hidden_extent_m,
        )
        for candidate in candidates:
            if self.bypass_direction and candidate.side != self.bypass_direction:
                continue
            # Choose a side only if its ENTIRE initial integer batch is clear.
            count = max(1, int(ceil(candidate.lateral_distance_m / self.rebar_pitch_m)))
            distance = count * self.rebar_pitch_m
            if not self._is_clear(obstacles, candidate.side, distance, blocked, motion_check):
                continue
            sign = 1.0 if candidate.side == '+X' else -1.0
            self._route_x = x
            self._side_target_x = x + sign * count * self.rebar_pitch_m
            pass_y = candidate.waypoints[-1][1]
            self._pass_target_y = (
                pass_y if self.allow_detour_past_endpoint else
                (min(pass_y, original.target_y_m) if original.direction == '+Y'
                 else max(pass_y, original.target_y_m))
            )
            self.detour_side = candidate.side
            self.phase = 'SIDESTEP'
            return True
        return False

    def _extra_pass_distance(self, obstacles) -> Optional[float]:
        """Use the newly visible box boundary when the full return is blocked."""
        x, y = self.position
        return_direction = '+X' if self._route_x > x else '-X'
        # Include the leading body extent beyond the route centre; a box can
        # block the returning body while lying beyond that centre line.
        end_x = self._route_x + (
            self.protected_footprint.x_max if return_direction == '+X'
            else self.protected_footprint.x_min
        )
        bounds = find_blocking_obstacle_bounds(
            tuple((px + x, py + y) for px, py in obstacles),
            self.position, AxisSegment(self.position, (end_x, y)),
            self.footprint, corridor_margin_m=self.clearance_m,
        )
        if bounds is None:
            return None
        original = self.steps[self.step_index]
        # One millimetre keeps the final body margin strictly outside the hit
        # boundary. This is a geometry-derived distance, not a repeated step.
        if original.direction == '+Y':
            target_y = bounds.y_max - self.protected_footprint.y_min + 0.001
            if not self.allow_detour_past_endpoint and target_y > original.target_y_m + _EPS:
                return None
            distance = target_y - y
        else:
            target_y = bounds.y_min - self.protected_footprint.y_max - 0.001
            if not self.allow_detour_past_endpoint and target_y < original.target_y_m - _EPS:
                return None
            distance = y - target_y
        return distance if distance > _EPS else None

    def wait_for_detour_resume(self):
        self.pause()
        self.awaiting_detour_resume = True
        self.message = 'Stopped before obstacle; call /coverage_resume to begin bypass'
        return None

    def next_segment(
        self,
        obstacles_base: Iterable[Point2D],
        blocked_directions: Iterable[str] = (),
        motion_check: Optional[Callable[[str, float], bool]] = None,
    ) -> Optional[MotionStep]:
        """Choose one checked segment from a fresh base-frame scan, or wait.

        ``blocked_directions`` identifies directions without usable scan coverage.
        ``motion_check(direction, distance)`` can reject an entire proposed leg
        for missing scan visibility or task boundaries, including during side
        selection. It must not send commands or update execution progress.
        There is no automatic timeout completion and no command reissue in flight.
        """
        if self.active_segment is not None or self.paused or self.completed:
            return None
        obstacles = tuple((float(x), float(y)) for x, y in obstacles_base)
        if any(not isfinite(x) or not isfinite(y) for x, y in obstacles):
            return self._wait('Scan contains invalid obstacle coordinates.')
        blocked = set(blocked_directions)
        original = self.steps[self.step_index]
        x, y = self.position
        direction = original.direction
        y_sign = 1.0 if direction == '+Y' else -1.0

        # Transitions do not move the robot; each dispatch still requires one
        # separate PLC completion and a new scan before this method is called again.
        for _ in range(5):
            if self.phase == 'COVERAGE':
                if direction.endswith('X'):
                    distance = abs(original.target_x_m - x)
                    if self._is_clear(obstacles, direction, distance, blocked, motion_check):
                        return self._dispatch(direction, distance)
                    return self._wait('Original lateral route is blocked; waiting for clearance.')
                distance = abs(original.target_y_m - y)
                if not self.detour_authorized:
                    if self.approach_dispatched:
                        return self.wait_for_detour_resume()
                    gap = directional_obstacle_clearance(
                        obstacles, 0.0, 0.0, direction, self.protected_footprint)
                    if gap is not None and gap < -_EPS:
                        return self._wait(
                            f'Hit inside protected body: gap={gap:.3f} m; '
                            'check self echoes or a too-close obstacle; no approach sent.')
                    if gap is not None and gap <= distance + _EPS:
                        # Stop 50 mm before the existing protected footprint.
                        # With 100 mm clearance this leaves a nominal 150 mm gap.
                        approach = max(0.0, gap - 0.05)
                        if approach < 0.001:
                            return self.wait_for_detour_resume()
                        if self._is_clear(obstacles, direction, approach, blocked, motion_check):
                            self.approach_dispatched = True
                            return self._dispatch(direction, approach)
                        return self._wait('Approach corridor is not fully observed and clear.')
                if self._is_clear(obstacles, direction, distance, blocked, motion_check):
                    return self._dispatch(direction, distance)
                if direction in blocked:
                    return self._wait('No usable scan coverage in the route direction.')
                if not self._begin_detour(obstacles, blocked, motion_check):
                    return self._wait('Both bypass sides are blocked or no obstacle boundary is visible.')

            elif self.phase == 'SIDESTEP':
                side_sign = 1.0 if self.detour_side == '+X' else -1.0
                reached_lane = side_sign * (x - self._side_target_x) >= -_EPS
                forward_distance = abs(self._pass_target_y - y)
                if reached_lane and direction in blocked:
                    return self._wait('Bypass lane reached, but forward scan coverage is missing.')
                if reached_lane and self._is_clear(obstacles, direction, forward_distance, blocked, motion_check):
                    self.phase = 'PASS'
                    continue
                # The initial sideways leg is one whole integer batch. After
                # it completes, an unclear forward corridor permits only one
                # extra root before another completion and fresh-scan check.
                distance = self.rebar_pitch_m if reached_lane else abs(self._side_target_x - x)
                if self._is_clear(obstacles, self.detour_side, distance, blocked, motion_check):
                    return self._dispatch(self.detour_side, distance)
                return self._wait('Committed bypass side is blocked; waiting for clearance.')

            elif self.phase == 'PASS':
                if y_sign * (y - self._pass_target_y) >= -_EPS:
                    self.phase = 'RETURN'
                    continue
                if direction in blocked:
                    return self._wait('No usable scan coverage in the bypass forward direction.')
                distance = abs(self._pass_target_y - y)
                if self._is_clear(obstacles, direction, distance, blocked, motion_check):
                    return self._dispatch(direction, distance)
                # The unseen part of a static box can require an extra lateral
                # root. Keep the existing side commitment, then retry forward.
                self._side_target_x = x
                self.phase = 'SIDESTEP'

            elif self.phase == 'RETURN':
                if abs(x - self._route_x) < _EPS:
                    if self.allow_detour_past_endpoint and y_sign * (y - original.target_y_m) > _EPS:
                        self.phase = 'REJOIN'
                        continue
                    self.phase = 'COVERAGE'
                    self.detour_side = None
                    self._finish_reached_route_steps()
                    if self.completed:
                        self.state = 'COMPLETED'
                        return None
                    original = self.steps[self.step_index]
                    direction = original.direction
                    continue
                return_direction = '+X' if self._route_x > x else '-X'
                distance = abs(self._route_x - x)
                if self._is_clear(obstacles, return_direction, distance, blocked, motion_check):
                    return self._dispatch(return_direction, distance)
                if return_direction in blocked:
                    return self._wait('No usable scan coverage for the full return to the route.')
                # Recompute from the observed far boundary; never creep ahead
                # in arbitrary 50 mm increments to search for a clear return.
                extra_distance = self._extra_pass_distance(obstacles)
                if extra_distance is not None and self._is_clear(
                    obstacles, direction, extra_distance, blocked, motion_check,
                ):
                    return self._dispatch(direction, extra_distance)
                if extra_distance is None:
                    return self._wait(
                        'Return to the coverage line is blocked; no permitted boundary-derived '
                        f'forward extension (allow_detour_past_endpoint={self.allow_detour_past_endpoint}, '
                        f'current_y={y:.3f}, endpoint_y={original.target_y_m:.3f}).')
                return self._wait(
                    f'Return corridor blocked; additional {direction} {extra_distance:.3f} m '
                    'is also blocked or unobserved; no command sent.')

            elif self.phase == 'REJOIN':
                # Overshoot is only a detour allowance, not route completion.
                # Reverse on the original line only after checking its entire
                # swept body. The original endpoint may itself be obstructed.
                delta = original.target_y_m - y
                if abs(delta) < _EPS:
                    self._finish_reached_route_steps()
                    return None
                correction_direction = '+Y' if delta > 0 else '-Y'
                if self._is_clear(obstacles, correction_direction, abs(delta), blocked, motion_check):
                    return self._dispatch(correction_direction, abs(delta))
                return self._wait(
                    f'Rejoined original line beyond endpoint; {correction_direction} '
                    f'{abs(delta):.3f} m correction blocked or unobserved. '
                    'Original endpoint not reached; do not reverse into the obstacle.')
        return self._wait('Waiting for a clear segment on the committed bypass side.')

# two_stage_positive_x_v1

# body_self_filter_v1

# stationary_return_endpoint_v1
