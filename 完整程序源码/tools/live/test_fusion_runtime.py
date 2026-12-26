"""Check the experiment boundary independently of WSL and sensors."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import fusion_runtime as fusion
import run_realtime as runner


class FusionTests(unittest.TestCase):
    def parse(self, *options):
        args = runner.build_parser().parse_args(options)
        fusion.configure(args, runner.DEFAULT_CONFIG)
        return args

    def test_ablation_matrix(self):
        for i, modules in enumerate(['', 'A', 'B', 'C', 'AB', 'AC', 'BC', 'ABC'], 15):
            args = self.parse('bridge-replay', '--ablation-group', str(i), '--fusion-seed', '123')
            self.assertEqual(args.fusion_modules, modules)
            self.assertEqual(args.fusion_seed, 123)
            self.assertEqual(args.timestamp_mode, 'device_rebuilt')
            self.assertEqual(args.imu_time_offset_ms, 95.)
            self.assertEqual(args.min_intensity, 5.)
            self.assertTrue(args.imu_calibration.is_file())
            self.assertTrue(args.enable_global_mapping)

    def test_no_implicit_live_replay(self):
        for mode in ['live', 'replay']:
            with self.assertRaises(ValueError):
                self.parse(mode, '--ablation-group', '22')
        with self.assertRaises(ValueError):
            self.parse('bridge-replay', '--fusion-modules', 'A', '--fusion-seed', '-1')
        live = self.parse('live', '--fusion-modules', 'AC')
        self.assertEqual(live.timestamp_mode, 'host')
        self.assertEqual(live.imu_time_offset_ms, 0.)

    def test_replay_controls(self):
        with self.assertRaises(ValueError):
            self.parse('live', '--fusion-modules', 'A', '--controlled-replay')
        opts = ['bridge-replay', '--ablation-group', '16']
        self.assertNotEqual(fusion.cache_key(self.parse(*opts)),
                            fusion.cache_key(self.parse(*opts, '--controlled-replay')))

    def test_loop_gate_requires_overlap_policy(self):
        for gate in ('strict', 'asymmetric'):
            for options in (['live'], ['bridge-replay'], ['bridge-replay', '--ablation-group', '15'],
                            ['bridge-replay', '--ablation-group', '16', '--loop-policy', 'drain']):
                with self.subTest(gate=gate, options=options), self.assertRaisesRegex(ValueError, '--loop-gate'):
                    self.parse(*options, '--loop-gate', gate)
        self.assertIsNone(self.parse('bridge-replay').loop_gate)
        self.assertIsNone(self.parse('live', '--fusion-modules', 'A').loop_gate)

    def test_loop_gate_default_and_cache(self):
        keys = set()
        for policy in ('verified', 'refined'):
            opts = ['bridge-replay', '--ablation-group', '15', '--loop-policy', policy]
            default = self.parse(*opts)
            self.assertEqual(default.loop_gate, 'asymmetric')
            explicit = self.parse(*opts, '--loop-gate', 'asymmetric')
            self.assertEqual(fusion.cache_key(default), fusion.cache_key(explicit))
            keys.add(fusion.cache_key(default))
            keys.add(fusion.cache_key(self.parse(*opts, '--loop-gate', 'strict')))
        self.assertEqual(len(keys), 4)

    def test_gate_build_session_and_summary(self):
        for gate in ('strict', 'asymmetric'):
            with self.subTest(gate=gate), tempfile.TemporaryDirectory() as temp:
                root = Path(temp)
                source = root / 'tools/live/fusion'
                source.mkdir(parents=True)
                out = root / 'run'
                args = self.parse('bridge-replay', '--ablation-group', '16', '--loop-policy', 'verified',
                                  '--loop-gate', gate, '--controlled-replay')

                def build(command, **kwargs):
                    self.assertEqual(command[-3:], ['verified', '1', gate])
                    (Path(command[-4]) / 'libglim.so').write_bytes(b'overlay')

                with patch.object(fusion, 'SOURCE', source), patch.object(runner, 'linux_path', str), \
                     patch.object(fusion.subprocess, 'run', side_effect=build):
                    runner.prepare(out, args)
                session = json.loads((out / 'session.json').read_text())['fusion']
                self.assertEqual(session['loop_gate'], gate)
                (out / 'loop_wait.csv').write_text('completed\n1\n')
                (out / 'fusion_A.csv').write_text('weak,run,valid\n0,0,1\n')
                path = out / 'loop_overlap.csv'
                for bad in ('', 'accepted\n2\n', 'accepted\naccepted\n'):
                    path.write_text(bad)
                    self.assertFalse(fusion.summarize(out))
                path.write_text('accepted\n')
                self.assertTrue(fusion.summarize(out))
                report = json.loads((out / 'fusion_summary.json').read_text())
                self.assertEqual(report['experiment'], session)
                self.assertEqual(report['loop_overlap'], {'tested': 0, 'accepted': 0})

    def test_wait_requires_graph_and_confirmation(self):
        with self.assertRaises(ValueError):
            self.parse('live', '--fusion-modules', 'A', '--loop-policy', 'drain')
        default = self.parse('bridge-replay', '--ablation-group', '15')
        wait = self.parse('bridge-replay', '--ablation-group', '15', '--loop-policy', 'drain')
        gate = self.parse('bridge-replay', '--ablation-group', '15', '--loop-policy', 'verified')
        self.assertEqual(len({fusion.cache_key(x) for x in (default, wait, gate)}), 3)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)
            (path / 'session.json').write_text('{"fusion":{"modules":"","loop_policy":"drain"}}')
            self.assertFalse(fusion.summarize(path))
            for completed in (0, 1):
                (path / 'loop_wait.csv').write_text(f'completed,ready_before,ready_after,wait_ms\n{completed},0,2,12\n')
                self.assertEqual(fusion.summarize(path), bool(completed))

            (path / 'session.json').write_text('{"fusion":{"modules":"","loop_policy":"refined"}}')
            self.assertFalse(fusion.summarize(path))
            (path / 'loop_overlap.csv').write_text('accepted\n0\n1\n')
            self.assertFalse(fusion.summarize(path))
            (path / 'loop_refinement.csv').write_text('completed,before,after,ms\n1,5,2,9\n')
            self.assertTrue(fusion.summarize(path))
            report = json.loads((path / 'fusion_summary.json').read_text())
            self.assertEqual(report['loop_overlap'], {'tested': 2, 'accepted': 1})

    def test_new_modes_require_a(self):
        self.assertEqual(self.parse('bridge-replay', '--ablation-group', '16').a_mode, 'legacy')
        args = self.parse('bridge-replay', '--ablation-group', '16', '--a-mode', 'selective')
        self.assertEqual(args.a_mode, 'selective')
        for group in (16, 19, 20, 22):
            args = self.parse('bridge-replay', '--ablation-group', str(group), '--a-mode', 'vertical')
            self.assertIn('A', args.fusion_modules)
        for options in ([], ['--fusion-modules', 'BC'], ['--ablation-group', '15']):
            with self.assertRaises(ValueError):
                self.parse('bridge-replay', *options, '--a-mode', 'vertical')

    def test_default_no_overlay(self):
        args = self.parse('bridge-replay')
        self.assertIsNone(fusion.prepare_overlay(args, None, None))

    def test_raw_input_only_needed_for_floor(self):
        with tempfile.TemporaryDirectory() as d:
            for name in ['A', 'B', 'C', 'ABC']:
                out = Path(d) / name
                args = self.parse('bridge-replay', '--fusion-modules', name)
                with patch.object(fusion, 'prepare_overlay', return_value={'modules': name}):
                    runner.prepare(out, args)
                config = json.loads((out / 'config/config_ros.json').read_text())
                self.assertEqual(config['glim_ros']['keep_raw_points'], 'B' in name)
                self.assertFalse(fusion.summarize(out))

    def test_summary_checks_budget_and_participation(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            (out / 'session.json').write_text('{"fusion":{"modules":"ABC"}}')
            (out / 'fusion_A.csv').write_text('weak,run,valid\n1,1,1\n')
            (out / 'fusion_B.csv').write_text('active\n0\n')
            for k in [99, 100]:
                (out / 'fusion_C.csv').write_text(f'k,output,swaps,ms\n100,{k},7,1.2\n')
                self.assertEqual(fusion.summarize(out), k == 100)
            report = json.loads((out / 'fusion_summary.json').read_text())
            self.assertEqual(report['A']['attenuated'], 1)
            self.assertEqual(report['B']['active'], 0)
            self.assertEqual(report['C']['changed'], 1)
            (out / 'summary.json').write_text('{"state":"complete","pose_count":3,"input_counts":{"points":1}}')
            self.assertFalse(fusion.summarize(out))
            (out / 'summary.json').write_text('{"state":"complete","pose_count":2,"input_counts":{"points":1}}')
            self.assertTrue(fusion.summarize(out))


if __name__ == '__main__':
    unittest.main()
