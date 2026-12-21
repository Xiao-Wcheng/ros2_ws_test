"""Execute generated rebar coverage and temporary detour motion steps."""

from enum import Enum, auto
from math import hypot, pi
from typing import Iterable, List, Optional, Sequence, Tuple

from rebar_coverage.path_generator import MotionStep

Point2D = Tuple[float, float]
ChassisCommandTuple = Tuple[int, float]


class ExecutionState(Enum):
    """States used while executing a coverage path."""

    WAITING_FOR_ODOM = auto()
    READY = auto()
    WAITING_FOR_TARGET = auto()
    PAUSED = auto()
    STOPPED = auto()
    COMPLETED = auto()
    ERROR = auto()


def direction_to_yaw(direction: str) -> float:
    """Return a route-display yaw without commanding robot rotation."""
    yaw_by_direction = {
        "+X": 0.0,
        "-X": pi,
        "+Y": pi / 2.0,
        "-Y": -pi / 2.0,
    }
    try:
        return yaw_by_direction[direction]
    except KeyError as error:
        raise ValueError(
            "Direction must be '+Y', '-Y', '+X', or '-X'."
        ) from error


def direction_to_motion_command(direction: str) -> int:
    """Convert a planned direction to a chassis command."""
    command_by_direction = {
        "+Y": 10,
        "-Y": 11,
        "+X": 8,
        "-X": 9,
    }

    try:
        return command_by_direction[direction]
    except KeyError as error:
        raise ValueError(
            "Direction must be '+Y', '-Y', '+X', or '-X'."
        ) from error


def motion_step_to_commands(step: MotionStep) -> List[ChassisCommandTuple]:
    """Convert one complete motion step into chassis commands."""
    motion_command = direction_to_motion_command(step.direction)

    if step.direction in ("+Y", "-Y"):
        return [
            (12, step.distance_m * 1000.0),
            (14, step.speed_m_s * 1000.0),
            (motion_command, 0.0),
        ]

    if step.direction in ("+X", "-X"):
        return [
            (13, float(step.rebar_count)),
            (15, step.speed_m_s * 1000.0),
            (motion_command, 0.0),
        ]

    raise ValueError("Direction must be '+Y', '-Y', '+X', or '-X'.")


def waypoints_to_motion_steps(
    waypoints: Sequence[Point2D],
    longitudinal_speed_m_s: float,
    lateral_speed_m_s: float,
    rebar_pitch_m: float,
    axis_tolerance_m: float = 1e-6,
) -> List[MotionStep]:
    """Convert metric orthogonal waypoints into executable motion steps."""
    if longitudinal_speed_m_s <= 0.0:
        raise ValueError("longitudinal_speed_m_s must be greater than zero")
    if lateral_speed_m_s <= 0.0:
        raise ValueError("lateral_speed_m_s must be greater than zero")
    if rebar_pitch_m <= 0.0:
        raise ValueError("rebar_pitch_m must be greater than zero")
    if axis_tolerance_m < 0.0:
        raise ValueError("axis_tolerance_m must not be negative")

    points = [(float(x), float(y)) for x, y in waypoints]
    if len(points) < 2:
        raise ValueError("detour path must contain at least two waypoints")

    steps: List[MotionStep] = []
    for start, target in zip(points, points[1:]):
        dx = target[0] - start[0]
        dy = target[1] - start[1]
        if abs(dx) <= axis_tolerance_m and abs(dy) <= axis_tolerance_m:
            continue
        if abs(dx) > axis_tolerance_m and abs(dy) > axis_tolerance_m:
            raise ValueError("detour waypoints must be axis-aligned")

        distance_m = hypot(dx, dy)
        if abs(dx) > axis_tolerance_m:
            direction = "+X" if dx > 0.0 else "-X"
            speed_m_s = lateral_speed_m_s
            rebar_count = distance_m / rebar_pitch_m
        else:
            direction = "+Y" if dy > 0.0 else "-Y"
            speed_m_s = longitudinal_speed_m_s
            rebar_count = 0.0

        steps.append(
            MotionStep(
                direction=direction,
                distance_m=distance_m,
                speed_m_s=speed_m_s,
                target_x_m=target[0],
                target_y_m=target[1],
                rebar_count=rebar_count,
            )
        )

    if not steps:
        raise ValueError("detour path contains no non-zero motion segment")
    return steps


def remaining_distance_m(
    step: MotionStep,
    odom_x_m: float,
    odom_y_m: float,
    position_tolerance_m: float,
) -> float:
    """Calculate distance remaining in the planned direction."""
    if step.direction == "+Y":
        remaining = step.target_y_m - odom_y_m
    elif step.direction == "-Y":
        remaining = odom_y_m - step.target_y_m
    elif step.direction == "+X":
        remaining = step.target_x_m - odom_x_m
    elif step.direction == "-X":
        remaining = odom_x_m - step.target_x_m
    else:
        raise ValueError("Direction must be '+Y', '-Y', '+X', or '-X'.")

    if remaining < -position_tolerance_m:
        raise ValueError("Robot has passed the current motion target.")
    return max(0.0, remaining)


def remaining_step_to_commands(
    step: MotionStep,
    odom_x_m: float,
    odom_y_m: float,
    rebar_pitch_m: float,
    position_tolerance_m: float,
) -> List[ChassisCommandTuple]:
    """Create commands for only the unfinished part of a step."""
    remaining_m = remaining_distance_m(
        step=step,
        odom_x_m=odom_x_m,
        odom_y_m=odom_y_m,
        position_tolerance_m=position_tolerance_m,
    )
    motion_command = direction_to_motion_command(step.direction)

    if step.direction in ("+Y", "-Y"):
        return [
            (12, remaining_m * 1000.0),
            (14, step.speed_m_s * 1000.0),
            (motion_command, 0.0),
        ]

    return [
        (13, remaining_m / rebar_pitch_m),
        (15, step.speed_m_s * 1000.0),
        (motion_command, 0.0),
    ]


def is_motion_step_complete(
    step: MotionStep,
    odom_x_m: float,
    odom_y_m: float,
    velocity_x_m_s: float,
    velocity_y_m_s: float,
    position_tolerance_m: float,
    velocity_tolerance_m_s: float,
) -> bool:
    """Return whether the robot reached the target and stopped."""
    position_error_m = hypot(
        odom_x_m - step.target_x_m,
        odom_y_m - step.target_y_m,
    )
    position_reached = position_error_m <= position_tolerance_m
    robot_stopped = (
        abs(velocity_x_m_s) <= velocity_tolerance_m_s
        and abs(velocity_y_m_s) <= velocity_tolerance_m_s
    )
    return position_reached and robot_stopped


class PathExecutionStateMachine:
    """Execute original coverage steps plus one replaceable detour queue."""

    def __init__(
        self,
        steps: List[MotionStep],
        position_tolerance_m: float = 0.01,
        velocity_tolerance_m_s: float = 0.001,
        rebar_pitch_m: float = 0.15,
    ) -> None:
        self.steps = list(steps)
        self.position_tolerance_m = position_tolerance_m
        self.velocity_tolerance_m_s = velocity_tolerance_m_s
        self.rebar_pitch_m = rebar_pitch_m

        self.state = ExecutionState.WAITING_FOR_ODOM
        self.step_index = 0
        self.command_index = 0
        self.has_odom = False
        self.error_message = ""

        self.odom_x_m = 0.0
        self.odom_y_m = 0.0
        self.velocity_x_m_s = 0.0
        self.velocity_y_m_s = 0.0

        self.active_commands: Optional[List[ChassisCommandTuple]] = None
        self.detour_steps: List[MotionStep] = []
        self.detour_step_index = 0

    @property
    def is_completed(self) -> bool:
        return self.state is ExecutionState.COMPLETED

    @property
    def active_source(self) -> str:
        return "detour" if self.detour_steps else "coverage"

    @property
    def original_step(self) -> Optional[MotionStep]:
        if self.step_index >= len(self.steps):
            return None
        return self.steps[self.step_index]

    @property
    def active_step(self) -> Optional[MotionStep]:
        if self.detour_steps:
            if self.detour_step_index >= len(self.detour_steps):
                return None
            return self.detour_steps[self.detour_step_index]
        return self.original_step

    def pause(self) -> bool:
        """Pause an active or prepared original/detour motion step."""
        if self.state not in (
            ExecutionState.READY,
            ExecutionState.WAITING_FOR_TARGET,
        ):
            return False
        self.state = ExecutionState.PAUSED
        self.command_index = 0
        self.active_commands = None
        return True

    def resume(self) -> bool:
        """Resume the current active step using its remaining distance."""
        if self.state is not ExecutionState.PAUSED:
            return False

        step = self.active_step
        if step is None:
            if self.original_step is None:
                self.state = ExecutionState.COMPLETED
                return True
            self.fail("No active motion step is available for resume.")
            return False

        try:
            remaining_m = remaining_distance_m(
                step=step,
                odom_x_m=self.odom_x_m,
                odom_y_m=self.odom_y_m,
                position_tolerance_m=self.position_tolerance_m,
            )
        except ValueError as error:
            self.fail(str(error))
            return False

        if remaining_m <= self.position_tolerance_m:
            self._advance_completed_step()
            return True

        self.active_commands = remaining_step_to_commands(
            step=step,
            odom_x_m=self.odom_x_m,
            odom_y_m=self.odom_y_m,
            rebar_pitch_m=self.rebar_pitch_m,
            position_tolerance_m=self.position_tolerance_m,
        )
        self.command_index = 0
        self.state = ExecutionState.READY
        return True

    def inject_detour(self, steps: Iterable[MotionStep]) -> bool:
        """Replace the temporary route while preserving the original step."""
        if self.state is not ExecutionState.PAUSED:
            return False
        detour = list(steps)
        if not detour:
            return False
        for step in detour:
            direction_to_motion_command(step.direction)
            if step.distance_m <= 0.0 or step.speed_m_s <= 0.0:
                raise ValueError("detour steps need positive distance and speed")

        self.detour_steps = detour
        self.detour_step_index = 0
        self.command_index = 0
        self.active_commands = None
        self.state = ExecutionState.READY
        return True

    def stop(self) -> None:
        """Cancel progression and block further commands."""
        if self.state is not ExecutionState.COMPLETED:
            self.state = ExecutionState.STOPPED
            self.command_index = 0
            self.active_commands = None
            self.detour_steps = []
            self.detour_step_index = 0

    def reset(self) -> None:
        """Clear original and temporary progress and wait for fresh odom."""
        self.state = ExecutionState.WAITING_FOR_ODOM
        self.step_index = 0
        self.command_index = 0
        self.has_odom = False
        self.error_message = ""
        self.active_commands = None
        self.detour_steps = []
        self.detour_step_index = 0
        self.odom_x_m = 0.0
        self.odom_y_m = 0.0
        self.velocity_x_m_s = 0.0
        self.velocity_y_m_s = 0.0

    def fail(self, message: str) -> None:
        self.state = ExecutionState.ERROR
        self.error_message = message
        self.active_commands = None

    def _advance_completed_step(self) -> None:
        if self.detour_steps:
            self.detour_step_index += 1
            self.command_index = 0
            self.active_commands = None
            if self.detour_step_index < len(self.detour_steps):
                self.state = ExecutionState.READY
                return

            self.detour_steps = []
            self.detour_step_index = 0
            self.state = ExecutionState.PAUSED
            if self.original_step is None:
                self.state = ExecutionState.COMPLETED
            else:
                self.resume()
            return

        self.step_index += 1
        self.command_index = 0
        self.active_commands = None
        if self.step_index >= len(self.steps):
            self.state = ExecutionState.COMPLETED
        else:
            self.state = ExecutionState.READY

    def update_odom(
        self,
        odom_x_m: float,
        odom_y_m: float,
        velocity_x_m_s: float,
        velocity_y_m_s: float,
    ) -> None:
        """Update odometry and advance when the active target is reached."""
        self.odom_x_m = odom_x_m
        self.odom_y_m = odom_y_m
        self.velocity_x_m_s = velocity_x_m_s
        self.velocity_y_m_s = velocity_y_m_s

        if self.state in (
            ExecutionState.PAUSED,
            ExecutionState.STOPPED,
            ExecutionState.COMPLETED,
            ExecutionState.ERROR,
        ):
            return

        if not self.has_odom:
            self.has_odom = True
            start_error_m = hypot(odom_x_m, odom_y_m)
            if start_error_m > self.position_tolerance_m:
                self.fail(
                    "Initial odom position is not at the origin: "
                    f"x={odom_x_m:.3f}, y={odom_y_m:.3f}"
                )
                return
            if not self.steps:
                self.state = ExecutionState.COMPLETED
                return
            self.state = ExecutionState.READY
            return

        if self.state is not ExecutionState.WAITING_FOR_TARGET:
            return

        current_step = self.active_step
        if current_step is None:
            self.fail("No active step while waiting for a target.")
            return

        if is_motion_step_complete(
            step=current_step,
            odom_x_m=odom_x_m,
            odom_y_m=odom_y_m,
            velocity_x_m_s=velocity_x_m_s,
            velocity_y_m_s=velocity_y_m_s,
            position_tolerance_m=self.position_tolerance_m,
            velocity_tolerance_m_s=self.velocity_tolerance_m_s,
        ):
            self._advance_completed_step()

    def next_command(self) -> Optional[ChassisCommandTuple]:
        """Return at most one chassis command per call."""
        if self.state is not ExecutionState.READY:
            return None
        step = self.active_step
        if step is None:
            self.fail("No active motion step is ready.")
            return None

        commands = (
            motion_step_to_commands(step)
            if self.active_commands is None
            else self.active_commands
        )
        command = commands[self.command_index]
        self.command_index += 1
        if self.command_index >= len(commands):
            self.state = ExecutionState.WAITING_FOR_TARGET
            self.active_commands = None
        return command
