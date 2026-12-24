"""The probe CLI uses an isolated compiler and a single, explicitly selected camera."""
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import d435i_factory as factory


class FactoryTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.sdk = Path(temp.name)
        for relative in ('include/librealsense2/rs.hpp', 'lib/x86_64-linux-gnu/librealsense2.so'):
            path = self.sdk / relative
            path.parent.mkdir(parents=True)
            path.touch()
        override = patch.object(factory, 'SDK', self.sdk)
        override.start()
        self.addCleanup(override.stop)
        runner = patch.object(factory.subprocess, 'run')
        self.run_probe = runner.start()
        self.addCleanup(runner.stop)

    def invoke(self, *args):
        stream = StringIO()
        with redirect_stdout(stream):
            factory.main(args)
        self.assertEqual(len(stream.getvalue().splitlines()), 1)
        return json.loads(stream.getvalue())

    def test_invalid_id_is_rejected_before_any_command(self):
        for args in [('DEMO-ONLY',), ('',), ('123456', '654321')]:
            self.assertIn('error', self.invoke(*args))
        self.run_probe.assert_not_called()

    def test_serial_factory_precision_and_private_executable_lifetime(self):
        raw = dict(serial='00123456789', depth_scale_m=0.0010000000474974513)
        self.run_probe.side_effect = [subprocess.CompletedProcess([], 0),
                                      subprocess.CompletedProcess([], 0, json.dumps(raw).encode())]
        self.assertEqual(raw, self.invoke(raw['serial']))
        build, read = self.run_probe.call_args_list
        self.assertEqual(build.args[0][-1], read.args[0][0])
        self.assertFalse(Path(read.args[0][0]).parent.exists())
        self.assertEqual(read.args[0][1:], [raw['serial']])
        self.assertTrue(read.kwargs['env']['LD_LIBRARY_PATH'].startswith(str(self.sdk / 'lib')))

    def test_wrong_serial_missing_camera_and_timeout_are_not_accepted(self):
        for result in [subprocess.CompletedProcess([], 0, b'{"serial":"999999"}'),
                       subprocess.CompletedProcess([], 1, b'', b'No camera'),
                       subprocess.TimeoutExpired('probe', 5)]:
            self.run_probe.side_effect = [subprocess.CompletedProcess([], 0), result]
            self.assertIn('error', self.invoke('123456'))
