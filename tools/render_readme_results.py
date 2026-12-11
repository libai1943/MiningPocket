"""Render all frozen results directly into README; never launch a planner."""
from pathlib import Path
import argparse, json, re, subprocess, sys
ROOT = Path(__file__).resolve().parents[1]
SUMMARY_START = '<!-- BEGIN GENERATED RESULT SUMMARY -->'
SUMMARY_END = '<!-- END GENERATED RESULT SUMMARY -->'
DETAIL_START = '<!-- BEGIN GENERATED CASE RESULTS -->'
DETAIL_END = '<!-- END GENERATED CASE RESULTS -->'


def number(x, places=3):
    return '—' if x is None else f'{x:.{places}f}'


def table(headers, data):
    out = ['| ' + ' | '.join(headers) + ' |', '| :--- | ' + ' | '.join(':---' if h == 'Outcome' else '---:' for h in headers[1:]) + ' |']
    out += ['| ' + ' | '.join(map(str, row)) + ' |' for row in data]
    return '\n'.join(out)


def render():
    raw = ROOT / 'results/publication/queries.jsonl'
    rows = [json.loads(s) for s in raw.read_text(encoding='utf-8').splitlines() if s]
    names = json.loads((ROOT/'config/display_names.json').read_text(encoding='utf-8'))
    configs = json.loads((ROOT/'config/ablations.json').read_text(encoding='utf-8'))['configurations']
    by = {(r['case'], r['method'], r['configuration']): r for r in rows}
    assert len(rows) == len(by) == 1900
    groups = [(m, 'full', names[m]) for m in names] + [('BRS', c['id'], c['display_name']) for c in configs]
    assert len(groups) == 19
    data = json.loads(subprocess.run([sys.executable, str(ROOT/'tools/recompute_metrics.py')],
                                    check=True, capture_output=True, encoding='utf-8').stdout)
    ext = data['comparison']
    brs = next(x for x in ext if x['method'] == 'BRS')
    assert len(data['comparison_common_success_cases']) == 91
    summary = [SUMMARY_START, '## Summary results',
        '### Table 1. BRS and nine external planners',
        'Success counts and planning-time statistics use all 100 tasks, including failures. '
        'Execution time, stops, cost, and relative-gap means use the same 91 common-success tasks. '
        'Best counts use all 100 tasks among successful external-comparison methods, including ties. '
        '`J = T_f + 10 N_s`; execution time is model-predicted vehicle time, separate from planning wall time.']
    external_rows = []
    for r in ext:
        external_rows.append(['`'+r['display_name']+'`', f"{r['successes']}/100",
            number(r['mean_planning_seconds_all']), number(r['median_planning_seconds_all']),
            number(r['p95_planning_seconds_all']), number(r['mean_execution_seconds_common'],2),
            number(r['mean_extra_stops_common'],2), number(r['mean_J_common'],2),
            number(r['mean_cost_gap_percent_common'],2), number(r['mean_computation_overhead_percent_common'],2),
            r['best_count_all100']])
    summary += [table(['Method','Success','Mean plan (s)','Median plan (s)','P95 plan (s)',
        'Mean execution (s)','Mean stops','Mean J (s)','Cost gap (%)','Time overhead (%)','Best /100'], external_rows),
        '### Table 2. BRS and nine ablations',
        'Each ablation is paired with the same BRS records on their shared successful tasks (paired N). '
        'Both cost columns and ΔJ use that pair-specific set; ΔJ is ablation cost minus BRS cost. '
        'W/T/L counts ablation wins, ties, and losses against BRS. '
        'Success counts and absolute planning times use all 100 attempts. '
        'The BRS reference row uses all 100 tasks and is the same measured reference as Table 1.']
    ablation_rows = [['`BRS` (reference)', '100/100', 100, number(brs['mean_planning_seconds_all']),
        number(brs['median_planning_seconds_all']), number(data['BRS_all100']['mean_J'],2),
        number(data['BRS_all100']['mean_J'],2), number(0,2), '—']]
    for r in data['ablations']:
        ablation_rows.append([r['display_name'],f"{r['successes']}/100",r['paired_common_count'],
            number(r['mean_planning_seconds_all']),number(r['median_planning_seconds_all']),
            number(r['mean_J_variant_common'],2),number(r['mean_J_BRS_common'],2),
            number(r['mean_J_difference'],2),f"{r['variant_wins']}/{r['ties']}/{r['BRS_wins']}"])
    summary += [table(['Configuration','Success','Paired N','Mean plan (s)','Median plan (s)',
        'Mean J (s)','Paired BRS J (s)','ΔJ (s)','W/T/L'],ablation_rows),
        '[View all 100 case tables below](#per-case-results).', SUMMARY_END]

    detail = [DETAIL_START, '## Per-case results',
        'All 100 tables are expanded below, with 19 rows each: BRS, nine external planners, and nine ablations. '
        'The BRS row appears once per case. The first ten rows correspond to Table 1; the remaining nine are BRS ablations. '
        'First and Plan are wall-clock times to the first complete feasible trajectory and final return. '
        'Execution = Move + Dwell; J adds the fixed extra-stop penalty. Stops exclude the common start/end rest states. '
        'Times and lengths are displayed to six decimals. Exact values, full paths, and search diagnostics are retained in '
        '[the 1,900 raw records](results/publication/queries.jsonl).',
        'Success (incumbent) is a valid returned trajectory retained when a search budget is reached. '
        'Timeout, Branch-I budget, and Search exhausted are unsuccessful queries with the recorded reason; '
        'missing trajectory metrics are shown as —. Search exhaustion is not a proof of geometric infeasibility.']
    for start in range(1,101,10):
        detail.append(' · '.join(f'[#{i}](#case-{i})' for i in range(start,start+10)))
    outcomes = {'timeout':'Timeout', 'branch_I_budget':'Branch-I budget', 'exhausted':'Search exhausted'}
    columns = ['Method / configuration','Outcome','First (s)','Plan (s)','Length (m)',
               'Move (s)','Dwell (s)','Execution (s)','Stops','Cusps','J (s)']
    for case in range(1,101):
        detail += [f'### Case #{case}',f'[Scene input](benchmark/case_{case:03}.json) · [Back to summary](#summary-results)']
        body = []
        for method, config, label in groups:
            r = by[case,method,config]
            outcome = ('Success (incumbent)' if r['reason']=='budget_with_incumbent' else 'Success') if r['success'] else outcomes[r['reason']]
            metric = lambda key: number(r.get(key),6) if r['success'] else '—'
            body.append(['`'+label+'`' if config=='full' else label,outcome,
                number(r.get('first_feasible_seconds'),6),number(r['planning_seconds'],6),
                metric('length'),metric('moving_seconds'),metric('dwell_seconds'),metric('execution_seconds'),
                str(r['extra_stops']) if r['success'] else '—',str(r['cusps']) if r['success'] else '—',metric('J')])
        detail.append(table(columns,body))
    detail.append(DETAIL_END)
    text = (ROOT/'README.md').read_text(encoding='utf-8')
    summary_text = '\n\n'.join(summary)
    detail_text = '\n\n'.join(detail)
    if SUMMARY_START in text:
        text = re.sub(re.escape(SUMMARY_START)+r'.*?'+re.escape(SUMMARY_END),lambda _:summary_text,text,flags=re.S)
    else:
        anchor = '## Verify the supplied records without running planners'
        assert text.count(anchor)==1
        text=text.replace(anchor,summary_text+'\n\n'+anchor)
    if DETAIL_START in text:
        text = re.sub(re.escape(DETAIL_START)+r'.*?'+re.escape(DETAIL_END),lambda _:detail_text,text,flags=re.S)
    else:
        text=text.rstrip()+'\n\n'+detail_text+'\n'
    old='python tools/verify_release.py\npython tools/recompute_metrics.py\n'
    new=old+'python tools/render_readme_results.py --check\n'
    if new not in text:
        assert old in text
        text=text.replace(old,new)
    return text


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true',help='Check the displayed tables without writing files')
    args=parser.parse_args()
    generated=render()
    target=ROOT/'README.md'
    if args.check:
        if generated != target.read_text(encoding='utf-8'):
            raise SystemExit('README tables are out of date; regenerate from the frozen records.')
    else:
        target.write_text(generated,encoding='utf-8',newline='')
    assert len(re.findall(r'^### Case #\d+$',generated,re.M))==100
    print(json.dumps({'summary_tables':2,'case_tables':100,'rows_per_case':19,'case_result_rows':1900,
                      'readme_bytes':len(generated.encode('utf-8')),'check_only':args.check}))

if __name__=='__main__':main()
