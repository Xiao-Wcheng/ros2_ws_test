"""Deterministic deadline for one physical obstacle stop event."""

from dataclasses import dataclass
from typing import Optional


@dataclass
class StopDeadline:
    deadline_s: Optional[float] = None

    def arm(
        self,
        now_s: float,
        wait_s: float,
    ) -> bool:
        """Start timing only if this stop event is not already timing."""
        if self.deadline_s is not None:
            return False

        self.deadline_s = (
            float(now_s)
            + max(0.0, float(wait_s))
        )
        return True

    def due(self, now_s: float) -> bool:
        return (
            self.deadline_s is not None
            and float(now_s) >= self.deadline_s
        )

    def clear(self) -> None:
        self.deadline_s = None

