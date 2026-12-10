# Recorded experiments and statistical scope

## Authoritative record set

`results/publication/queries.jsonl` contains 1,900 records: the 1,000 task–method records in `results/evidence/external/queries.jsonl`, followed by the 900 non-`full` BRS ablation records in `results/evidence/internal/queries.jsonl`. No numeric trajectory or timing field is modified during this selection.

The 100 BRS `full` records in the external batch are the reference used in the paper's effectiveness, ablation, and comparison summaries. The raw internal batch retains its own `full` measurements as acquisition evidence; they are excluded from the authoritative set and do not form another published BRS result.

The raw internal batch contains three explicitly nonrecursive single-branch configurations. Their commands include `--no-prefix`; the other configurations follow `config/ablations.json`. The original acquisition manifests and process logs remain in the evidence directory.

## Metrics

The fixed score is `J = execution_seconds + 10 * extra_stops`. Actual moving, stationary steering, shifting, and settling durations contribute to execution time. The additional stop penalty is an operating preference, not another physical wait.

For each task, the best tested cost and fastest successful planning time are the minima over successful methods. Relative cost gaps and relative planning-time overheads are computed against these per-task baselines. External quality and relative-time averages use the intersection where all ten methods succeed (91 tasks). Absolute planning-time means, medians, maxima, and success rates use all 100 attempts per method. Best counts use all 100 tasks among successful methods, including ties within the stated numerical comparison tolerance.

Ablations are paired separately with the single BRS reference on each pair's common-success tasks. Their success and absolute planning-time statistics retain all 100 attempts. Failures are not assigned zero trajectory cost.

## Validation and timing evidence

The external batch contains 991 successful returned trajectories, all passing the recorded finer-mesh geometric and execution audit. The internal validation report covers its recorded successful paths. Each successful query is returned within the 10-second limit and has a first-feasible time no later than its return time.

The recorded source and task fingerprints identify the inputs actually used. `tools/verify_release.py` checks these against the release. Source snapshots include no executable or optimizer runtime. The archived process log uses sampled process snapshots; it is not evidence that the whole operating system was exclusively idle.

To re-evaluate stored paths with a built executable, use `comparison.exe validate-results . --out results/publication/queries.jsonl`. This evaluates existing trajectories and does not search for new ones. The release preparation did not run new planning experiments.

The original acquisition runners and development test harnesses are retained under `repro/measured_runners` and `repro/measured_tests` for fingerprint correspondence. Their captured machine paths are evidence, not the public run interface. Use `tools/run_study.py` for a new study.
