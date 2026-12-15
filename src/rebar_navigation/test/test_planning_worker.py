from threading import Event
from time import sleep

from rebar_navigation.planning_worker import PlanningWorker


def test_planning_worker_does_not_block_caller():
    gate = Event()

    def planner(deadline_monotonic_s):
        gate.wait(timeout=0.2)
        return 123

    worker = PlanningWorker()

    assert worker.submit(
        planner,
        budget_s=0.5,
    )

    # 提交以后主线程不能被规划器卡住
    assert worker.poll() is None

    gate.set()
    sleep(0.05)

    result = worker.poll()

    assert result is not None
    assert result.status == 'ok'
    assert result.value == 123

    worker.shutdown()
