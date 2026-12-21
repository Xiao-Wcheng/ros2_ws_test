from robot_navigation.stop_deadline import StopDeadline


def test_stop_deadline_is_not_reset_by_repeated_messages():
    timer = StopDeadline()

    assert timer.arm(now_s=10.0, wait_s=5.0)
    assert timer.deadline_s == 15.0

    # 同一次停车过程中重复收到消息，绝不能重新计时
    assert not timer.arm(now_s=12.0, wait_s=5.0)
    assert timer.deadline_s == 15.0

    assert not timer.due(14.99)
    assert timer.due(15.0)

    # 本次停车结束
    timer.clear()

    # 下一次真正停车，可以重新计5秒
    assert timer.arm(now_s=30.0, wait_s=5.0)
    assert timer.deadline_s == 35.0


def test_deadline_module_contains_only_deadline_state():
    import robot_navigation.stop_deadline as module

    assert hasattr(module, "StopDeadline")
    assert not hasattr(module, "should_arm_from_timer")
