#!/usr/bin/env python3
"""Read the chassis heartbeat and binding trigger for Studio.

Run from the ROS environment with --ip <PLC IPv4>. The project profile uses
192.168.1.1, Snap7 TCP 102, rack 0, slot 1. CONNECTED only means both bytes
were readable. This process cannot certify standstill or binding completion.
"""

import argparse
import ctypes as ct
from ipaddress import IPv4Address
from pathlib import Path
import signal
import sys
from threading import Event
import time


# Keep the monitor separate from the real command bridge's /plc_status.
STATUS = '/studio/plc_status'
TRIGGER = '/studio/plc_trigger'
HEARTBEAT_NS, SAMPLE_NS = 2_000_000_000, 100_000_000
NODE = 'studio_plc_monitor'
ROOT = Path(__file__).resolve().parents[3]
S7_AREA_MK, S7_WL_BYTE = 0x83, 0x02
PING_TIMEOUT, SEND_TIMEOUT, RECV_TIMEOUT = 3, 4, 5


def plc_ip(value):
    ip = IPv4Address(value)
    if (ip.is_unspecified or ip.is_loopback or ip.is_multicast or ip.is_reserved
            or ip.packed[0] == 0):
        raise ValueError('Expected a unicast PLC IPv4 address')
    return str(ip)


def library_path(root=ROOT):
    for folder in ('install/chassis_control/lib', 'install/lib',
                   'third_party/snap7/build/bin/linux'):
        path = (root / folder / 'libsnap7.so').resolve()
        if path.is_relative_to(root) and path.is_file():
            return path
    raise FileNotFoundError('Project libsnap7.so missing. Build chassis_control with Snap7.')


def bind(lib):
    # S7Object is pointer-sized. ctypes defaults to a 32-bit int return value.
    handle, integer, pointer = ct.c_size_t, ct.c_int, ct.c_void_p
    signatures = {
        'Cli_Create': (handle, []),
        'Cli_Destroy': (None, [ct.POINTER(handle)]),
        'Cli_SetParam': (integer, [handle, integer, pointer]),
        'Cli_ConnectTo': (integer, [handle, ct.c_char_p, integer, integer]),
        'Cli_ReadArea': (integer, [handle, integer, integer, integer, integer, integer, pointer]),
        'Cli_Disconnect': (integer, [handle]),
    }
    for name, (result, args) in signatures.items():
        func = getattr(lib, name)
        func.restype, func.argtypes = result, args
    return lib


def check(code, operation):
    if code:
        raise OSError(f'Snap7 {operation} failed (0x{code & 0xffffffff:08x})')


def probe(lib, handle):
    # Same reads and validity rule as chassis_control's Session::probe().
    # MB610 may be any byte. Never clear either completion latch.
    horizontal, longitudinal = ct.c_uint8(), ct.c_uint8()
    for offset, value in ((600, horizontal), (610, longitudinal)):
        check(lib.Cli_ReadArea(handle, S7_AREA_MK, 0, offset, 1, S7_WL_BYTE,
                               ct.byref(value)), f'read MB{offset}')
    return horizontal.value in (0, 1)


def read_trigger(lib, handle, sampled_at):
    # M62.0 alone is meaningful. A failed read cannot establish a low level.
    value = ct.c_uint8()
    try:
        check(lib.Cli_ReadArea(handle, S7_AREA_MK, 0, 62, 1, S7_WL_BYTE,
                               ct.byref(value)), 'read MB62')
    except OSError:
        return 'unknown'
    return f'{value.value & 1};{sampled_at}'


class SourceConflict(RuntimeError):
    """Another node also owns PLC feedback."""


def exclusive(node, expected):
    names = node.get_node_names()
    return ('s7_plc_bridge' not in names and names.count(NODE) == 1
            and not node.count_publishers('/chassis_command_ack')
            and not node.count_publishers('/plc_status')
            and node.count_publishers(STATUS) == expected
            and node.count_publishers(TRIGGER) == expected)


def check_source(node, expected):
    if not exclusive(node, expected):
        raise SourceConflict('PLC bridge or overlapping feedback source detected')


def monitor(node, message, lib, ip, wait):
    address = plc_ip(ip).encode('ascii')
    # Give DDS discovery time before opening a connection. Never publish a
    # disconnect for another bridge, including one that joins while we run.
    if wait(0.8):
        return
    check_source(node, 0)
    output = node.create_publisher(message, STATUS, 1)
    trigger = node.create_publisher(message, TRIGGER, 1)
    if wait(0.2):
        return
    check_source(node, 1)
    handle = ct.c_size_t(lib.Cli_Create())
    connected = False
    final = 'DISCONNECTED'
    try:
        if not handle.value:
            raise OSError('Snap7 client creation failed')
        # Local client timeouts only. Snap7 uses TCP port 102 by default.
        timeout = ct.c_int32(800)
        for param in (PING_TIMEOUT, SEND_TIMEOUT, RECV_TIMEOUT):
            check(lib.Cli_SetParam(handle, param, ct.byref(timeout)), 'client timeout')
        check(lib.Cli_ConnectTo(handle, address, 0, 1), 'connect')
        connected = True
        next_probe = next_trigger = 0
        while not wait(0):
            check_source(node, 1)
            now = time.monotonic_ns()
            if now >= next_probe:
                next_probe = now + HEARTBEAT_NS
                if not probe(lib, handle):
                    final = 'FAULT'
                    raise RuntimeError('Unexpected MB600 bits. Check the PLC completion contract.')
                if wait(0):
                    break
                check_source(node, 1)
                output.publish(message(data='CONNECTED'))
            # Use the start of the read, so a slow response still ages correctly.
            sampled_at = time.monotonic_ns()
            if sampled_at >= next_trigger:
                next_trigger = sampled_at + SAMPLE_NS
                sample = read_trigger(lib, handle, sampled_at)
                if wait(0):
                    break
                check_source(node, 1)
                trigger.publish(message(data=sample))
            delay = min(next_probe, next_trigger) - time.monotonic_ns()
            if delay > 0 and wait(delay / 1e9):
                break
    except SourceConflict:
        final = None
        raise
    finally:
        if connected:
            lib.Cli_Disconnect(handle)
        if handle.value:
            lib.Cli_Destroy(ct.byref(handle))
        if final and exclusive(node, 1):
            trigger.publish(message(data='unknown'))
            output.publish(message(data=final))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--ip', type=plc_ip, required=True)
    args = parser.parse_args()
    from rclpy import create_node, init, shutdown
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    # No subscriptions, application services or timers. DDS handles discovery.
    init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        lib = bind(ct.CDLL(str(library_path())))
        node = create_node(NODE, start_parameter_services=False)
        monitor(node, String, lib, args.ip, stop.wait)
    except (OSError, AttributeError, RuntimeError, ValueError) as exc:
        print(f'PLC monitor: {exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
