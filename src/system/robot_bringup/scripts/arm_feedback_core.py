"""Validate RML63 feedback and return measured radians in official joint order."""

import math
import re
import xml.etree.ElementTree as ET


ARM_NAMES = tuple(f'joint{i}' for i in range(1, 7))
CHASSIS_NAMES = ('J-lun1', 'J-lun2', 'J-lun3', 'J-lun4', 'J-DG1', 'J-qigang')
MAX_AGE_NS = 500_000_000
# /arm/status is an unstamped String. Track receipt age independently of the
# timestamp on /arm/joint_states. Reject the mock driver and controller faults.
HARDWARE = re.compile(
    r'mode=hardware moving=[01] armed=[01] fault=0 controller_busy=[01] state=.+'
)


class Feedback:
    """Accept only new, complete samples from the current hardware publishers."""

    def __init__(self, model):
        robot = ET.fromstring(model)
        self.limits = {}
        for name in ARM_NAMES:
            limit = robot.find(f"joint[@name='{name}'][@type='revolute']/limit")
            if limit is None:
                raise ValueError(f'Missing revolute joint limits for {name}')
            lower, upper = float(limit.attrib['lower']), float(limit.attrib['upper'])
            if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
                raise ValueError(f'Invalid joint limits for {name}')
            self.limits[name] = lower, upper
        self.source = None
        self.status_ns = None
        self.latest_stamp = 0
        self.last_stamp = 0
        self.last_rx = None
        self.problem = 'waiting_for_hardware'

    def invalidate(self, reason):
        self.source = None
        self.last_rx = None
        self.problem = reason

    def status(self, text, source, monotonic_ns):
        if not source:
            self.invalidate('missing_or_duplicate_driver')
        elif not HARDWARE.fullmatch(text) or ' error=' in text:
            self.invalidate('not_healthy_hardware')
        else:
            if self.source != source:
                self.invalidate('waiting_for_sample')
            self.source = source
            self.status_ns = monotonic_ns

    def update(self, names, positions, stamp_ns, now_ns, monotonic_ns, source):
        """Return each valid sample once. Preserve the wrist's full turn count."""
        if not self._ready(source, monotonic_ns):
            return None
        if stamp_ns <= self.latest_stamp or not 0 <= now_ns - stamp_ns <= MAX_AGE_NS:
            self.problem = 'invalid_timestamp'
            return None
        self.latest_stamp = stamp_ns
        if (len(names) != len(ARM_NAMES) or set(names) != self.limits.keys()
                or len(positions) != len(ARM_NAMES)
                or not all(type(q) in (int, float) and math.isfinite(q) for q in positions)):
            self.problem = 'invalid_joint_data'
            return None
        measured = dict(zip(names, positions))
        for name, (lower, upper) in self.limits.items():
            if not lower <= measured[name] <= upper:
                self.problem = f'outside_display_limits_{name}'
                return None
        self.last_stamp = stamp_ns
        self.last_rx = monotonic_ns
        self.problem = ''
        return [measured[name] for name in ARM_NAMES]

    def _ready(self, source, monotonic_ns):
        if self.source is not None:
            if self.source != source:
                self.invalidate('driver_changed')
            elif monotonic_ns - self.status_ns > MAX_AGE_NS:
                self.invalidate('status_stale')
        return self.source is not None

    def summary(self, now_ns, monotonic_ns, source):
        self._ready(source, monotonic_ns)
        if not self.problem:
            if (monotonic_ns - self.last_rx > MAX_AGE_NS
                    or not 0 <= now_ns - self.last_stamp <= MAX_AGE_NS):
                self.problem = 'sample_stale'
        return self.problem or 'live'
