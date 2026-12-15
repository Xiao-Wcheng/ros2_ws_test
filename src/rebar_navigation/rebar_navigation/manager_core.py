"""Deterministic obstacle wait, resume, detour, and replan state machine."""

from enum import Enum, auto
from typing import Optional, Tuple


class ManagerState(Enum):
    """High-level avoidance coordination states."""

    IDLE = auto()
    PAUSE_REQUESTED = auto()
    WAITING_FOR_CLEAR = auto()
    RESUME_REQUESTED = auto()
    PLANNING = auto()
    DETOUR_RUNNING = auto()
    SAFE_STOP = auto()


class Action(Enum):
    """Side effects requested from the ROS wrapper."""

    REQUEST_PAUSE = auto()
    REQUEST_RESUME = auto()
    REQUEST_PLAN = auto()


def parse_coverage_state(value: str) -> Tuple[str, str]:
    """Parse the standard ``STATE:source`` coverage status string."""
    state, separator, source = value.partition(":")
    if not separator or not state or source not in ("coverage", "detour"):
        raise ValueError(
            "coverage state must use STATE:coverage or STATE:detour"
        )
    return state, source


class ObstacleManagerCore:
    """Pure state machine used by the ROS detour manager node."""

    def __init__(
        self,
        wait_timeout_s: float = 5.0,
        clear_confirm_s: float = 1.0,
        replan_retry_s: float = 2.0,
        detour_accept_timeout_s: float = 1.5,
    ) -> None:
        if wait_timeout_s <= 0.0:
            raise ValueError("wait_timeout_s must be greater than zero")
        if clear_confirm_s <= 0.0:
            raise ValueError("clear_confirm_s must be greater than zero")
        if replan_retry_s <= 0.0:
            raise ValueError("replan_retry_s must be greater than zero")
        if detour_accept_timeout_s <= 0.0:
            raise ValueError(
                "detour_accept_timeout_s must be greater than zero"
            )

        self.wait_timeout_s = float(wait_timeout_s)
        self.clear_confirm_s = float(clear_confirm_s)
        self.replan_retry_s = float(replan_retry_s)
        self.detour_accept_timeout_s = float(detour_accept_timeout_s)
        self.state = ManagerState.IDLE
        self.wait_started_s: Optional[float] = None
        self.clear_started_s: Optional[float] = None
        self.next_retry_s: Optional[float] = None
        self.detour_source_seen = False
        self.detour_publish_s: Optional[float] = None

    @staticmethod
    def _moving_state(coverage_state: str) -> bool:
        return coverage_state == "WAITING_FOR_TARGET"

    def _start_pause(self) -> Tuple[Action, ...]:
        self.state = ManagerState.PAUSE_REQUESTED
        self.wait_started_s = None
        self.clear_started_s = None
        return (Action.REQUEST_PAUSE,)

    def _update_clear_tracking(
        self,
        now_s: float,
        clear: bool,
    ) -> bool:
        if not clear:
            self.clear_started_s = None
            return False
        if self.clear_started_s is None:
            self.clear_started_s = now_s
            return False
        return now_s - self.clear_started_s >= self.clear_confirm_s

    def update(
        self,
        now_s: float,
        coverage_state: str,
        active_source: str,
        hazard: bool,
        scan_fresh: bool,
        robot_stopped: bool,
    ) -> Tuple[Action, ...]:
        """Advance state and return zero or more requested side effects."""
        effective_hazard = hazard or (
            self._moving_state(coverage_state) and not scan_fresh
        )

        if self.state is ManagerState.IDLE:
            # Real-time braking is owned exclusively by gazebo_motion_bridge.
            # The high-level manager enters PAUSE_REQUESTED only after a real
            # low-level stop event/status is observed by the ROS wrapper.
            return ()

        if self.state is ManagerState.DETOUR_RUNNING:
            if active_source == "detour":
                self.detour_source_seen = True
                self.detour_publish_s = None
            elif active_source == "coverage" and self.detour_source_seen:
                self.state = ManagerState.IDLE
                self.detour_source_seen = False
                self.detour_publish_s = None
                return ()

            if not self.detour_source_seen:
                # A published path is not considered accepted until the
                # executor reports source=detour.  If it was rejected or lost,
                # stay stopped and republish a freshly validated plan instead
                # of hanging forever in a false DETOUR_RUNNING state.
                if (
                    active_source == "coverage"
                    and self._moving_state(coverage_state)
                ):
                    return self._start_pause()
                if (
                    coverage_state == "PAUSED"
                    and self.detour_publish_s is not None
                    and now_s - self.detour_publish_s
                    >= self.detour_accept_timeout_s
                ):
                    self.state = ManagerState.PLANNING
                    return (Action.REQUEST_PLAN,)
                return ()

            # Do not re-brake an accepted/running detour from the high-level
            # scan state.  A new obstacle is stopped by gazebo_motion_bridge;
            # its physical stop event then starts the same pause/wait/replan flow.
            return ()

        if self.state is ManagerState.PAUSE_REQUESTED:
            if coverage_state == "PAUSED" and robot_stopped:
                self.state = ManagerState.WAITING_FOR_CLEAR
                self.wait_started_s = now_s
                self.clear_started_s = None
            return ()

        if self.state is ManagerState.WAITING_FOR_CLEAR:
            if self._update_clear_tracking(
                now_s,
                clear=(not effective_hazard and scan_fresh),
            ):
                self.state = ManagerState.RESUME_REQUESTED
                return (Action.REQUEST_RESUME,)

            if (
                self.wait_started_s is not None
                and now_s - self.wait_started_s >= self.wait_timeout_s
                and scan_fresh
                and effective_hazard
            ):
                self.state = ManagerState.PLANNING
                return (Action.REQUEST_PLAN,)
            return ()

        if self.state is ManagerState.RESUME_REQUESTED:
            if coverage_state in ("READY", "WAITING_FOR_TARGET"):
                self.state = ManagerState.IDLE
            return ()

        if self.state is ManagerState.PLANNING:
            return ()

        if self.state is ManagerState.SAFE_STOP:
            if self._update_clear_tracking(
                now_s,
                clear=(not effective_hazard and scan_fresh),
            ):
                self.state = ManagerState.RESUME_REQUESTED
                return (Action.REQUEST_RESUME,)
            if (
                effective_hazard
                and scan_fresh
                and self.next_retry_s is not None
                and now_s >= self.next_retry_s
            ):
                self.state = ManagerState.PLANNING
                return (Action.REQUEST_PLAN,)
            return ()

        return ()

    def pause_request_failed(self) -> None:
        """Allow a failed pause service request to be retried safely."""
        if self.state is ManagerState.PAUSE_REQUESTED:
            self.state = ManagerState.IDLE

    def resume_request_failed(self) -> None:
        """Return to clear confirmation after a failed resume request."""
        if self.state is ManagerState.RESUME_REQUESTED:
            self.state = ManagerState.WAITING_FOR_CLEAR
            self.clear_started_s = None

    def plan_finished(self, success: bool, now_s: float) -> None:
        """Report whether the most recent detour planning attempt worked."""
        if self.state is not ManagerState.PLANNING:
            raise RuntimeError("plan result received outside PLANNING state")
        if success:
            self.state = ManagerState.DETOUR_RUNNING
            self.detour_source_seen = False
            self.detour_publish_s = now_s
            self.next_retry_s = None
            self.clear_started_s = None
        else:
            self.state = ManagerState.SAFE_STOP
            self.detour_publish_s = None
            self.next_retry_s = now_s + self.replan_retry_s
            self.clear_started_s = None
