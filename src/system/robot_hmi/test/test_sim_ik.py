"""RealMan offline IK tests, including the packaged Linux SDK when present."""
import math
from pathlib import Path
import platform
import sys
from unittest import TestCase, skipUnless
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import sim_ik as ik


def request():
    return {'target_mm': [-451., 0., -201.], 'lift_mm': 100, 'q_rad': ik._model()['home']}


def tilted():
    c, s = math.cos(.09), math.sin(.09)
    return [[-c, 0., -s], [0., 1., 0.], [s, 0., -c]]


def jaw_in_base(model, q, axis=None):
    # Independently replay Studio's generated URDF chain. The simulated tool
    # target is the CAD jaw center, not the nominal Abc or flange origin.
    p = model['jaw'][3:12:4] + [1.] if axis is None else [float(i == axis) for i in range(4)]
    for f, a in reversed(list(zip(model['frames'], q))):
        c, s = math.cos(a), math.sin(a)
        x, y, z, w = p
        p = [c * x - s * y, s * x + c * y, z, w]
        p = [sum(u * v for u, v in zip(f[k:k + 4], p)) for k in (0, 4, 8, 12)]
    return [220.5 * p[3] - p[0], -p[1], p[2] + 114.2 * p[3]]


class SimIKTest(TestCase):
    def test_reject_malformed_or_non_finite_inputs_before_loading_sdk(self):
        p = request()
        with patch.object(ik.subprocess, 'run') as run:
            for value in (None, {}, dict(p, address='localhost'), dict(p, q_rad=[0.] * 5),
                          dict(p, lift_mm=True), dict(p, lift_mm=0), dict(p, lift_mm=201),
                          dict(p, target_mm=[0., math.nan, 1]), dict(p, q_rad=[math.inf] * 6)):
                self.assertEqual(ik.plan(value), {'ok': False, 'error': ik.INVALID})
            self.assertEqual(ik.plan(dict(p, target_mm=[-3000., 0., 0.])),
                             {'ok': False, 'error': '超出执行范围'})
            run.assert_not_called()

    def test_reject_malformed_and_improper_rotations(self):
        with patch.object(ik.subprocess, 'run') as run:
            for bad in (None, [0.] * 9, tilted()[:2], tilted()[:2] + [[0., 0., math.nan]],
                        [[1., 0., 0.], [0., 1., 0.], [0., 0., -1.]],
                        [[1., 0., 0.], [1., 0., 0.], [0., 0., 1.]],
                        [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.1]]):
                self.assertEqual(ik.plan(dict(request(), R_B_G=bad))['error'], ik.INVALID)
            run.assert_not_called()

    def test_full_rotation_is_applied_to_offset_and_quaternion(self):
        model, r = ik._model(), tilted()
        self.assertTrue(ik._request(dict(request(), R_B_G=r)))
        position, quat = ik._flange(model, [-451., 0., -201.], r)
        dx, dy, dz = model['jaw'][3:12:4]
        self.assertAlmostEqual(position[0], -451 + math.cos(.09) * dx + math.sin(.09) * dz)
        self.assertAlmostEqual(position[1], -dy)
        self.assertAlmostEqual(position[2], -201 - math.sin(.09) * dx + math.cos(.09) * dz)
        self.assertLess(math.dist(quat, [-math.sin(.045), 0., math.cos(.045), 0.]), 1e-12)
        self.assertEqual(ik._wxyz([[0, 0, 1], [1, 0, 0], [0, 1, 0]]), (.5, .5, .5, .5))

    def test_missing_sdk_does_not_produce_synthetic_joints(self):
        with patch.object(ik.subprocess, 'run', side_effect=OSError):
            self.assertEqual(ik.plan(request()), {'ok': False, 'error': ik.UNAVAILABLE})

    def test_fk_rejection_and_late_ik_failure_discard_partial_paths(self):
        class Algorithms:
            def __init__(self):
                self.calls = 0
                self.offset = 0.
                self.jump = False
                self.flip = False

            def rm_algo_inverse_kinematics(self, handle, params, out):
                assert handle is None
                assert params.flag == 0
                self.calls += 1
                self.goal = params.pose
                out[:] = params.seed[:]
                if self.jump and self.calls == 2:
                    out[0] += 45.
                return int(self.calls == 3)

            def rm_algo_forward_kinematics(self, handle, q):
                assert handle is None
                self.goal.wxyz[:] = [1., 0., 0., 0.] if self.flip else [-x for x in self.goal.wxyz]
                self.goal.xyz[2] += self.offset
                return self.goal

        sdk = Algorithms()
        failure = ik._solve(sdk, ik._model(), request())
        self.assertEqual(failure['error'], '超出执行范围')
        self.assertEqual(sdk.calls, 3)
        self.assertNotIn('path_rad', failure)
        sdk.offset = .01
        self.assertFalse(ik._solve(sdk, ik._model(), request())['ok'])
        sdk = Algorithms()
        sdk.flip = True
        failure = ik._solve(sdk, ik._model(), dict(request(), R_B_G=tilted()))
        self.assertIn('正解校验', failure['error'])
        sdk = Algorithms()
        sdk.jump = True
        failure = ik._solve(sdk, ik._model(), dict(request(), R_B_G=tilted()))
        self.assertIn('不连续', failure['error'])

    @skipUnless(sys.platform.startswith('linux') and platform.machine() == 'x86_64'
                and ik.LIB.is_file(), 'Packaged Linux x86_64 SDK required')
    def test_sdk_solves_all_knots_against_urdf_and_rejects_outside(self):
        model = ik._model()
        for p in (request(), dict(request(), R_B_G=tilted())):
            result = ik.plan(p)
            self.assertTrue(result['ok'], result)
            self.assertEqual(result['solver'], ik.SOLVER)
            self.assertEqual(len(result['path_rad']), 51)
            for i, q in enumerate(result['path_rad']):
                goal = p['target_mm'].copy()
                goal[2] += 100 - 2 * i
                self.assertTrue(ik._valid(q, model))
                self.assertLess(math.dist(jaw_in_base(model, q), goal), .01)
                if 'R_B_G' in p:
                    for axis, col in enumerate(zip(*p['R_B_G'])):
                        self.assertLess(math.dist(jaw_in_base(model, q, axis), col), .0001)
        self.assertEqual(ik.plan(dict(request(), target_mm=[-1400., 0., -201.]))['error'], ik.OUTSIDE)
