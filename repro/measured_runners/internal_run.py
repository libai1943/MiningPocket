"""Run the fixed 100-task, ten-configuration study sequentially in native C++."""
from pathlib import Path
from types import SimpleNamespace
import argparse, datetime, hashlib, json, math, shutil, subprocess, time
import psutil
from study_common import Study

parser = argparse.ArgumentParser()
parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
parser.add_argument('--cpu', type=int, default=2)
parser.add_argument('--destination', type=Path)
parser.add_argument('--configurations', nargs='+')
args = parser.parse_args()
root = args.root.resolve()
dest = args.destination or root / 'results/internal_ablation100'
dest.mkdir(parents=True, exist_ok=True)
target = dest / 'queries.jsonl'
if target.exists():
    raise SystemExit('Output already exists; preserve it and explicitly choose a new study directory.')
plan = json.loads((root / 'docs/internal_ablation_plan.json').read_text(encoding='utf-8'))
if args.configurations:
    known = {c['id'] for c in plan['configurations']}
    assert set(args.configurations) <= known
    plan['configurations'] = [c for c in plan['configurations'] if c['id'] in args.configurations]
plan['status'] = 'locked for execution'
plan['method']['search_allowance_values'] = {'tau_small_seconds': .25, 'tau_medium_seconds': .10}
plan['method']['allowance_status'] = 'Fixed before the 1000-query study; post-direct search allowances.'
(dest / 'study_plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2), encoding='utf-8')
configs = [c['id'] for c in plan['configurations']]
prefixes = {c['id']: c['prefixes'] for c in plan['configurations']}
psutil.Process().cpu_affinity([args.cpu])
opts = SimpleNamespace(root=root, exe=root/'build/miningpocket.exe', audit=dest/'environment')
opts.audit.mkdir(exist_ok=True)
# Keep the executable and sources associated with these measurements together.
shutil.copy2(opts.exe, dest/'miningpocket.exe')
snapshot = dest/'source'
for folder in ('src', 'include', 'tools'):
    shutil.copytree(root/folder, snapshot/folder, ignore=shutil.ignore_patterns('__pycache__', '*.exe'))
for file in ('CMakeLists.txt', 'benchmark/parameters.json', 'docs/internal_ablation_plan.json'):
    out = snapshot/file
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(root/file, out)

done = 0
started = time.monotonic()
counts = {c: [0, 0] for c in configs}
with Study(opts, 'internal_ablation') as study, target.open('w', encoding='utf-8') as out:
    for case in range(1, 101):
        scene = json.loads((root/f'benchmark/case_{case:03}.json').read_text(encoding='utf-8'))
        angle = abs(math.atan2(math.sin(scene['start'][2]-scene['goal'][2]),
                               math.cos(scene['start'][2]-scene['goal'][2]))) * 180/math.pi
        group = 'small' if angle <= 45 else 'medium' if angle <= 135 else 'large'
        offset = (case-1) % len(configs)
        for config in configs[offset:]+configs[:offset]:
            cmd = [str(opts.exe), 'run', str(root), '--case', str(case), '--method', 'BRS',
                   '--configuration', config]
            if not prefixes[config]:
                cmd.append('--no-prefix')
            cp = subprocess.run(cmd, capture_output=True, text=True, check=True, timeout=15)
            rec = json.loads(cp.stdout)
            assert rec['configuration'] == config and rec['case'] == case
            assert rec['small_search_seconds'] == .25 and rec['medium_search_seconds'] == .10
            if rec['success']:
                assert rec['planning_seconds'] <= 10
                local_branch = rec['branch'].split('+')[-1]
                enabled = {'only_I': ('I-',), 'only_II': ('II-',), 'only_III': ('III-',)}
                if config in enabled:
                    assert local_branch.startswith(enabled[config]), (case, config, rec['branch'])
                if rec['branch'].startswith('I-'):
                    assert rec['cusps'] == 0 and all(p[3] == -1 for p in rec['path'])
                if not prefixes[config]:
                    assert rec['prefix_depth'] == 0
                    assert not rec['branch'].startswith('prefix+')
                    if config == 'only_I':
                        assert rec['cusps'] == 0
            rec.update(angle_degrees=angle, angle_class=group,
                       prefixes_enabled=prefixes[config], command=cmd,
                       recorded_at=datetime.datetime.now().isoformat())
            out.write(json.dumps(rec, separators=(',', ':'))+'\n')
            out.flush()
            done += 1
            counts[config][1] += 1
            counts[config][0] += int(rec['success'])
            if not rec['success'] and config == 'full':
                print('FULL FAILURE', case, rec['reason'], round(rec['planning_seconds'], 4), flush=True)
        if case % 5 == 0:
            print(json.dumps({'cases_completed': case, 'queries': done,
                              'elapsed_seconds': round(time.monotonic()-started, 1),
                              'success_attempts': counts}), flush=True)
(dest/'completion.json').write_text(json.dumps({'queries': done, 'counts': counts,
                                               'elapsed_seconds': time.monotonic()-started}, indent=2),
                                    encoding='utf-8')
print('COMPLETE', target, flush=True)
