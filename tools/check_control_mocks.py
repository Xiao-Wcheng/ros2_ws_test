#!/usr/bin/env python3
"""Exercise only simulated ROS endpoints with a private namespace on loopback."""
from contextlib import contextmanager
import os
from pathlib import Path
import secrets
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from robot_interfaces.msg import BindingState as State
from robot_interfaces.srv import Bind
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


def require(check, label):
    if not check:
        raise RuntimeError(label)


def wait(node, check, label, seconds=6):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if check():
            return
        rclpy.spin_once(node, timeout_sec=0.04)
    raise TimeoutError(label)


def call(node, client, req):
    require(client.wait_for_service(timeout_sec=5), client.srv_name)
    future = client.call_async(req)
    wait(node, future.done, client.srv_name)
    return future.result()


@contextmanager
def simulated(arm=False, outcome=None):
    package, executable = (('arm_control', 'arm_driver') if arm else
                           ('binding_control', 'binding_mock'))
    prefix = Path(get_package_prefix(package))
    require(prefix == Path(__file__).resolve().parents[1]/'install'/package,
            'Source this project setup.bash before running mock tests')
    args = [prefix/'lib'/package/executable, '--ros-args']
    ns = '/mock_' + secrets.token_hex(8)
    args.extend(['-r', '__ns:=' + ns])
    if arm:
        args.extend(['-p', 'mode:=mock', '-p', 'allow_motion:=true'])
    elif outcome:
        args.extend(['-p', 'trigger_only:=false', '-p', 'outcome:=' + outcome])
    node = rclpy.create_node('client', namespace=ns)
    proc = subprocess.Popen(args)
    try:
        yield node
        require(proc.poll() is None, f'{package} exited unexpectedly')
    finally:
        node.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def test_binding(outcome=None):
    with simulated(outcome=outcome) as node:
        states = []
        node.create_subscription(State, 'binding/state', states.append, 10)
        service = node.create_client(Bind, 'binding/command')
        wait(node, lambda: states and states[-1].feedback_valid, 'binding feedback')
        target = 'mock' if outcome else 'mock_trigger_only'
        session = states[-1].session_id
        require(states[-1].mode == target and session, 'mock target and session')

        def send(operation, number, confirmed=False, epoch=session):
            request = Bind.Request(target=target, session_id=epoch, request_id=number,
                                   operation=operation, operator_confirmed=confirmed)
            return call(node, service, request).accepted

        require(not send(Bind.Request.START, 1, True, 0), 'reject invalid session')
        if not outcome:
            require(states[-1].needs_initial_check, 'startup inhibit')
            require(not send(Bind.Request.START, 1, True), 'block before inspection')
            require(send(Bind.Request.INITIALIZE, 0, True), 'startup inspection')
            require(not send(Bind.Request.START, 1), 'reject missing confirmation')
        require(send(Bind.Request.START, 1, True), 'accept first command')
        require(not send(Bind.Request.START, 2, True), 'no overlap')
        if not outcome:
            wait(node, lambda: any(s.trigger for s in states), 'trigger high')
            wait(node, lambda: not states[-1].trigger, 'simulated PLC self-reset')
            require(states[-1].phase == State.UNCONFIRMED, 'reset is not completion')
            require(not send(Bind.Request.START, 2, True), 'no implicit replay after reset')
            require(send(Bind.Request.CONFIRM, 1, True), 'operator acknowledgement')
            wait(node, lambda: states[-1].phase == State.OPERATOR_CONFIRMED, 'confirmed')
            require(not send(Bind.Request.START, 1, True), 'no duplicate')
        else:
            final = State.SUCCEEDED if outcome == 'success' else State.FAULT
            wait(node, lambda: states[-1].phase == final, outcome)
            require(any(s.phase == State.BUSY for s in states), 'busy edge')
            if final == State.FAULT:
                require(not send(Bind.Request.START, 2, True), 'fault must block')
        print('Binding mock OK', outcome or 'single bit, timed reset and confirmation', flush=True)


def test_arm():
    with simulated(arm=True) as node:
        samples, statuses = [], []
        node.create_subscription(JointState, 'arm/joint_states', samples.append, 5)
        node.create_subscription(String, 'arm/status', lambda m: statuses.append(m.data), 10)
        permit = node.create_publisher(Bool, 'arm/interlock', 1)
        move = node.create_publisher(JointState, 'arm/movej', 1)
        enable = node.create_client(SetBool, 'arm/enable')
        stop = node.create_client(Trigger, 'arm/stop')
        wait(node, lambda: samples and statuses and permit.get_subscription_count() == 1
             and move.get_subscription_count() == 1, 'arm feedback')
        require('mode=mock' in statuses[-1], 'refuse non-mock arm')
        require(not call(node, enable, SetBool.Request(data=True)).success, 'no permit')
        node.create_timer(0.05, lambda: permit.publish(Bool(data=True)))
        permit.publish(Bool(data=True))
        sample_count = len(samples) + 3
        wait(node, lambda: len(samples) >= sample_count,
             'permit delivery')
        require(call(node, enable, SetBool.Request(data=True)).success, 'enable mock')
        msg = JointState()
        msg.name = [f'joint{i}' for i in range(1, 7)]
        msg.position = [0.04, 0., 0., 0., 0., 0.]
        msg.header.stamp = node.get_clock().now().to_msg()
        move.publish(msg)
        wait(node, lambda: 'at target' in statuses[-1], 'simulated MoveJ')
        require(abs(samples[-1].position[0]-0.04)<1e-6, 'joint radians')
        require(call(node, stop, Trigger.Request()).success, 'disarm')
        print('Arm mock OK: no permit, one enable, joint feedback and disarm', flush=True)


if __name__ == '__main__':
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = str(160 + secrets.randbelow(46))
    rclpy.init(args=[])
    try:
        test_arm()
        test_binding()
        for result in ('success', 'timeout', 'fault', 'disconnect', 'interlock'):
            test_binding(result)
    finally:
        rclpy.shutdown()
