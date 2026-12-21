"""Single-flight background planning for detours."""

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from time import monotonic
from typing import Any, Callable, Optional


@dataclass(frozen=True)
class PlanningWorkerResult:
    status: str
    value: Any = None
    elapsed_s: float = 0.0
    error: str = ""


class PlanningWorker:
    """Run one deadline-aware planner without blocking ROS callbacks."""

    def __init__(self) -> None:
        self._executor = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix="detour_astar",
        )
        self._future: Optional[Future] = None

    @property
    def busy(self) -> bool:
        return self._future is not None

    def submit(
        self,
        planner: Callable[..., Any],
        *,
        budget_s: float,
        **kwargs,
    ) -> bool:
        if self._future is not None:
            return False

        budget = max(0.001, float(budget_s))

        def run() -> PlanningWorkerResult:
            started = monotonic()
            deadline = started + budget

            try:
                value = planner(
                    deadline_monotonic_s=deadline,
                    **kwargs,
                )
                return PlanningWorkerResult(
                    status="ok",
                    value=value,
                    elapsed_s=monotonic() - started,
                )

            except TimeoutError as error:
                return PlanningWorkerResult(
                    status="timeout",
                    elapsed_s=monotonic() - started,
                    error=str(error),
                )

            except Exception as error:
                return PlanningWorkerResult(
                    status="error",
                    elapsed_s=monotonic() - started,
                    error=repr(error),
                )

        self._future = self._executor.submit(run)
        return True

    def poll(self) -> Optional[PlanningWorkerResult]:
        if self._future is None or not self._future.done():
            return None

        future = self._future
        self._future = None
        return future.result()

    def shutdown(self) -> None:
        self._executor.shutdown(
            wait=False,
            cancel_futures=True,
        )
