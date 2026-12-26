"""Opt-in GLIM CPU experiment overlay, shared by all eight ablation groups."""
import csv
import hashlib
import json
from pathlib import Path
import shutil
import statistics
import subprocess
import tempfile

SOURCE = Path(__file__).resolve().parent / 'fusion'
GROUPS = dict(enumerate(('', 'A', 'B', 'C', 'AB', 'AC', 'BC', 'ABC'), 15))


def add_arguments(parser):
    choices = parser.add_mutually_exclusive_group()
    choices.add_argument('--ablation-group', type=int, choices=GROUPS,
                         help='Bridge replay with the complete WT-1b baseline and experimental group 15..22')
    choices.add_argument('--fusion-modules', choices=list(GROUPS.values())[1:],
                         help='Enable selected CPU modules only, preserving other CLI options')
    parser.add_argument('--controlled-replay', action='store_true',
                        help='Numbered replay: single-thread grid sampling and constant whole-second clock translation')
    parser.add_argument('--loop-policy', choices=('original', 'drain', 'verified', 'refined'), default='original',
                        help='Numbered replay only: wait for loops, verify overlap, or also refine final poses')
    parser.add_argument('--loop-gate', choices=('asymmetric', 'strict'),
                        help='Verified/refined overlap test (default asymmetric, strict for legacy runs)')
    parser.add_argument('--a-mode', choices=('legacy', 'vertical', 'selective'), default='legacy',
                        help='A: original model, gravity-only, or smooth selective attenuation')
    parser.add_argument('--fusion-seed', type=int, default=5489, help='Front-end sampling / RANSAC seed')


def configure(args, default_config):
    if args.controlled_replay and args.ablation_group is None:
        raise ValueError('--controlled-replay requires a numbered replay')
    if args.loop_policy != 'original' and args.ablation_group is None:
        raise ValueError('--loop-policy requires a numbered replay')
    if args.loop_policy in ('verified', 'refined'):
        args.loop_gate = args.loop_gate or 'asymmetric'
    elif args.loop_gate is not None:
        raise ValueError('--loop-gate requires --loop-policy verified or refined')
    if args.a_mode != 'legacy' and 'A' not in GROUPS.get(args.ablation_group, args.fusion_modules or ''):
        raise ValueError('--a-mode requires module A')
    if args.ablation_group is None and not args.fusion_modules:
        return
    if args.mode not in ('bridge-replay', 'live'):
        raise ValueError('Experimental modules require bridge-replay or live')
    if not 0 <= args.fusion_seed <= 0xffffffff:
        raise ValueError('Expected a uint32 fusion seed')
    if args.ablation_group is not None:
        if args.mode != 'bridge-replay' or args.config.resolve() != default_config.resolve():
            raise ValueError('Numbered ablation groups require bridge-replay and the default GLIM CPU config')
        args.fusion_modules = GROUPS[args.ablation_group]
        args.timestamp_mode = 'device_rebuilt'
        args.imu_time_offset_ms = 95.
        args.min_intensity = 5.
        args.imu_calibration = default_config.parent / 'calibration/h30_six_face_20261206.json'
        args.enable_global_mapping = True
    cfg = json.loads((args.config / 'config.json').read_text(encoding='utf-8'))['global']

    def read(name):
        return json.loads((args.config / cfg[name]).read_text(encoding='utf-8'))

    if args.loop_policy != 'original':
        graph = read('config_global_mapping')['global_mapping']
        if (graph['so_name'] != 'libglobal_mapping_pose_graph.so' or graph['registration_type'] != 'GICP'
                or graph['loop_candidate_eval_per_thread'] < 1 or graph['num_threads'] < 1
                or graph['loop_candidate_buffer_size'] < 1):
            raise ValueError('Expected GLIM CPU GICP pose graph and positive loop batch sizes')
    odom = read('config_odometry')['odometry_estimation']
    if odom['so_name'] != 'libodometry_estimation_cpu.so' or odom['registration_type'] != 'GICP':
        raise ValueError('The experimental overlay requires GLIM CPU GICP')
    if 'C' in args.fusion_modules and not read('config_preprocess')['preprocess']['use_random_grid_downsampling']:
        raise ValueError('Module C requires the original random grid sampler')


def cache_key(args):
    h = hashlib.sha256(f'{args.distro}:{args.rootfs}'.encode())
    if args.controlled_replay:
        h.update(b'controlled')
    if args.loop_policy != 'original':
        h.update(args.loop_policy.encode())
    if args.loop_gate:
        h.update(args.loop_gate.encode())
    for path in sorted(SOURCE.iterdir()):
        if path.suffix in ('.cpp', '.hpp', '.py', '.sh'):
            h.update(path.name.encode())
            h.update(path.read_bytes())
    return h.hexdigest()


def prepare_overlay(args, code, linux_path):
    if getattr(args, 'ablation_group', None) is None and not getattr(args, 'fusion_modules', None):
        return None
    key = cache_key(args)
    cache = SOURCE.parents[2] / 'tmp' / 'fusion_native' / key
    cache.mkdir(parents=True, exist_ok=True)
    lib = cache / 'libglim.so'
    if not lib.exists():
        print('Building experimental GLIM overlay and testing A/B/C...', flush=True)
        with tempfile.TemporaryDirectory(dir=cache) as build:
            subprocess.run(['wsl.exe', '-d', args.distro, '--exec', 'bash', linux_path(SOURCE / 'build.sh'),
                            args.rootfs, linux_path(build), args.loop_policy, str(int(args.controlled_replay)),
                            args.loop_gate or ''], check=True, stdin=subprocess.DEVNULL)
            (Path(build) / lib.name).replace(lib)
    dest = code / lib.name
    shutil.copyfile(lib, dest)
    return {'group': args.ablation_group, 'modules': args.fusion_modules, 'seed': args.fusion_seed,
            'controlled_replay': args.controlled_replay, 'a_mode': args.a_mode,
            'loop_policy': args.loop_policy, 'loop_gate': args.loop_gate, 'build_key': key,
            'library_sha256': hashlib.sha256(dest.read_bytes()).hexdigest()}


def _first_record(path):
    if not path.is_file():
        return {}
    with path.open(encoding='utf-8', newline='') as stream:
        return next(csv.DictReader(stream), None) or {}


def summarize(output):
    settings = json.loads((output / 'session.json').read_text(encoding='utf-8'))
    experiment = settings.get('fusion')
    if not experiment:
        return True
    report = {'experiment': experiment, 'passed': True, 'warnings': []}
    summary = output / 'summary.json'
    run = json.loads(summary.read_text(encoding='utf-8')) if summary.exists() else {}
    packets = output / 'acquisition/sent_packets.bin'
    if packets.exists():
        digest = hashlib.sha256()
        with packets.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        report['sent_packets_sha256'] = digest.hexdigest()
    if run and (run.get('state') != 'complete' or not run.get('pose_count')):
        report['passed'] = False
    if experiment.get('loop_policy', 'original') != 'original':
        wait = _first_record(output / 'loop_wait.csv')
        report['loop_wait'] = wait
        if wait.get('completed') != '1':
            report['passed'] = False
            report['warnings'].append('Loop detection did not confirm completion before save')
    if experiment.get('loop_policy') in ('verified', 'refined'):
        path = output / 'loop_overlap.csv'
        if path.is_file():
            with path.open(encoding='utf-8', newline='') as stream:
                reader = csv.DictReader(stream)
                decisions = [r.get('accepted') for r in reader]
                if 'accepted' not in (reader.fieldnames or []) or any(d not in ('0', '1') for d in decisions):
                    report['passed'] = False
                    report['warnings'].append('Invalid loop coverage decisions')
            report['loop_overlap'] = {'tested': len(decisions), 'accepted': decisions.count('1')}
        else:
            report['passed'] = False
            report['warnings'].append('Missing loop coverage decisions')
    if experiment.get('loop_policy') == 'refined':
        check = _first_record(output / 'loop_refinement.csv')
        report['refinement'] = check
        if check.get('completed') != '1':
            report['passed'] = False
            report['warnings'].append('Batch refinement failed or missing')
    for name in 'ABC':
        if name not in experiment['modules'] and (output / f'fusion_{name}.csv').exists():
            report['warnings'].append(f'Unexpected telemetry from disabled module {name}')
            report['passed'] = False
    for name in experiment['modules']:
        path = output / f'fusion_{name}.csv'
        rows = []
        if path.is_file():
            with path.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
        info = report[name] = {'frames': len(rows)}
        if run:
            expected = (run['input_counts']['points'] if name == 'C' else max(0, run['pose_count'] - 1))
            info['expected_frames'] = expected
            if len(rows) != expected:
                report['passed'] = False
                report['warnings'].append(f'{name} telemetry count mismatch')
        if not rows:
            report['passed'] = False
        elif name == 'A':
            info['attenuated'] = sum(int(r['weak']) > 0 for r in rows)
            info['longest_run'] = max(int(r['run']) for r in rows)
            info['invalid'] = sum(r['valid'] != '1' for r in rows)
            if 'up_gain' in rows[0]:
                gains = [float(row['up_gain']) for row in rows]
                info['median_up_gain'] = statistics.median(gains)
                if any(not 0 < g <= 1.000001 for g in gains):
                    report['passed'] = False
                    report['warnings'].append('Invalid A vertical information gain')
            if info['attenuated'] == len(rows):
                report['warnings'].append('A attenuated at least one direction on every matched frame')
        elif name == 'B':
            info['active'] = sum(int(r['active']) for r in rows)
            if not info['active']:
                report['warnings'].append('B found no sustained floor support')
        elif name == 'C':
            info['changed'] = sum(int(r['swaps']) > 0 for r in rows)
            info['budget_errors'] = sum(r['k'] != r['output'] for r in rows)
            report['passed'] &= not info['budget_errors']
            info['total_replacements'] = sum(int(r['swaps']) for r in rows)
            info['median_ms'] = statistics.median(float(r['ms']) for r in rows)
            if not info['changed']:
                report['warnings'].append('C did not replace any samples')
    (output / 'fusion_summary.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    return report['passed']
