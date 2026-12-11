# MiningPocket

Code and reproducibility data for **BRS: Branching and Recursive Sampling for Motion Planning of Autonomous Mining Trucks in Narrow Unstructured Loading Pockets**.

The C++17 framework provides BRS, nine comparison planners, nine BRS ablations, the fixed Cases #1–#100, and a common trajectory evaluator. Planning does not require MATLAB, MATLAB Engine, MATLAB Runtime, or Navigation Toolbox.

[Summary tables](#summary-results) · [100 detailed case tables](#per-case-results) · [100 BRS path images](#brs-trajectories-all-100-tasks)

## Recorded study

[results/publication/queries.jsonl](results/publication/queries.jsonl) is the authoritative 1,900-query dataset:

- 100 BRS queries, used as the single reference throughout;
- 900 queries for nine external planners;
- 900 queries for nine internal ablations.

Each query retains its success or failure, planning time, first complete feasible time, and diagnostics. Successful records include the complete piecewise-curvature path and its execution time, stops, cusps, and cost. There are no additional benchmark tasks or extended-time results in this dataset.

The external planners are `hybrid A* search (HA*)`, `CC-A*`, BIAGT, `RRT*-Connect`, BiRRT-HC, CC-PRM, `HA*+CG`, `HA*+LIOM`, and C-MINLP. Machine keys remain `HA`, `HA+CG`, and `HA+LIOM`; [config/display_names.json](config/display_names.json) defines the display names.

BRS solves all 100 tasks. The ten-method common-success set has 91 tasks. Quality comparisons use that common set, while success rates and absolute planning-time statistics use all 100 attempts. Best-result counts are computed per task among successful methods, including ties. These are best tested results, not certificates of global optimality.

<!-- BEGIN GENERATED RESULT SUMMARY -->

## Summary results

### Table 1. BRS and nine external planners

Success counts and planning-time statistics use all 100 tasks, including failures. Execution time, stops, cost, and relative-gap means use the same 91 common-success tasks. Best counts use all 100 tasks among successful external-comparison methods, including ties. `J = T_f + 10 N_s`; execution time is model-predicted vehicle time, separate from planning wall time.

| Method | Success | Mean plan (s) | Median plan (s) | P95 plan (s) | Mean execution (s) | Mean stops | Mean J (s) | Cost gap (%) | Time overhead (%) | Best /100 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | 100/100 | 0.326 | 0.036 | 0.851 | 63.04 | 0.41 | 67.10 | 9.08 | 3130.28 | 25 |
| `HA*` | 100/100 | 0.026 | 0.015 | 0.041 | 87.64 | 3.75 | 125.11 | 110.42 | 141.06 | 0 |
| `CC-A*` | 92/100 | 1.462 | 0.274 | 9.808 | 74.36 | 0.42 | 78.53 | 23.49 | 7676.56 | 24 |
| `BIAGT` | 100/100 | 0.009 | 0.008 | 0.018 | 86.21 | 3.63 | 122.47 | 106.43 | 0.80 | 0 |
| `RRT*-Connect` | 100/100 | 0.821 | 0.842 | 1.026 | 104.47 | 5.00 | 154.47 | 150.97 | 10837.56 | 0 |
| `BiRRT-HC` | 100/100 | 0.905 | 1.007 | 1.040 | 92.93 | 1.34 | 106.33 | 69.84 | 12247.30 | 0 |
| `CC-PRM` | 100/100 | 0.534 | 0.511 | 0.594 | 79.02 | 0.90 | 88.03 | 40.97 | 7393.40 | 3 |
| `HA*+CG` | 100/100 | 1.154 | 0.851 | 3.025 | 80.50 | 1.98 | 100.28 | 65.84 | 13175.98 | 0 |
| `HA*+LIOM` | 100/100 | 3.166 | 3.336 | 4.191 | 64.98 | 0.65 | 71.46 | 16.30 | 42540.25 | 12 |
| `C-MINLP` | 99/100 | 3.290 | 2.971 | 8.464 | 67.36 | 1.66 | 83.95 | 32.09 | 40805.18 | 48 |

### Table 2. BRS and nine ablations

Each ablation is paired with the same BRS records on their shared successful tasks (paired N). Both cost columns and ΔJ use that pair-specific set; ΔJ is ablation cost minus BRS cost. W/T/L counts ablation wins, ties, and losses against BRS. Success counts and absolute planning times use all 100 attempts. The BRS reference row uses all 100 tasks and is the same measured reference as Table 1.

| Configuration | Success | Paired N | Mean plan (s) | Median plan (s) | Mean J (s) | Paired BRS J (s) | ΔJ (s) | W/T/L |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` (reference) | 100/100 | 100 | 0.326 | 0.036 | 69.74 | 69.74 | 0.00 | — |
| Uniform I-II-III | 99/100 | 99 | 0.395 | 0.035 | 72.41 | 69.08 | 3.34 | 0/89/10 |
| Branch I only | 66/100 | 66 | 0.070 | 0.017 | 67.39 | 62.38 | 5.00 | 0/56/10 |
| Branch II only | 55/100 | 55 | 2.025 | 0.779 | 82.00 | 75.14 | 6.86 | 4/33/18 |
| Branch III only | 84/100 | 84 | 0.306 | 0.218 | 83.23 | 70.35 | 12.87 | 17/8/59 |
| Uniform I-III-II | 99/100 | 99 | 0.353 | 0.037 | 72.40 | 69.08 | 3.32 | 15/67/17 |
| Layered Branch I | 100/100 | 100 | 0.404 | 0.013 | 73.74 | 69.74 | 4.00 | 0/54/46 |
| Two entrance classes | 100/100 | 100 | 0.366 | 0.035 | 70.07 | 69.74 | 0.32 | 0/99/1 |
| First-feasible Branch I | 100/100 | 100 | 0.360 | 0.013 | 72.65 | 69.74 | 2.91 | 0/56/44 |
| Without prefixes | 97/100 | 97 | 0.286 | 0.035 | 68.40 | 68.40 | 0.00 | 0/97/0 |

[View all 100 case tables below](#per-case-results).

<!-- END GENERATED RESULT SUMMARY -->

## Verify the supplied records without running planners

Python 3 and its standard library are sufficient:

```text
python tools/verify_release.py
python tools/recompute_metrics.py
python tools/render_readme_results.py --check
```

The first command checks file hashes, the 1,900-record composition, source/input identity, deadline accounting, single-branch ablation semantics, and common `HA*` front ends. The second recomputes comparison and paired-ablation summaries from the authoritative records. Neither launches a planner. The archived finer-mesh trajectory validation is in [results/evidence](results/evidence).

## Build

The complete measured framework targets 64-bit Windows. Use a C++17 compiler and CMake 3.18 or later; the recorded optimized build used LLVM-MinGW Clang with `-std=c++17 -O3 -DNDEBUG -static`. JSON and HC/CC steering sources are bundled.

```text
cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release
cmake --build native/build --config Release
```

For a single-configuration MinGW build the program is `native/build/comparison.exe`. No experiment is run by building.

`HA*+LIOM` and C-MINLP additionally require an appropriately licensed native Ipopt C-ABI runtime. The recorded solver uses MA27. Those DLLs are not distributed here. Place a compatible runtime in `native/runtime/ipopt`, or create a local settings file with `tools/configure_ipopt.py`. Read [dependency and build requirements](docs/DEPENDENCIES.md) before running optimization methods. The planner sources use the Windows loader directly.

## Run a query

Run from the repository root:

```text
native/build/comparison.exe run . --case 30 --method BRS --settings config/formal_settings.json
native/build/comparison.exe run . --case 3 --method HA --settings config/formal_settings.json
native/build/comparison.exe run . --case 3 --method BRS --configuration only_I --no-prefix --settings config/formal_settings.json
```

The shared wall-clock limit is 10 seconds, with a 0.2-second return reserve. Query timing includes map indexing, search, collision checking, and time parameterization; process startup, scene-file reading, serialization, and plotting are outside it. All methods use the same physical truck, buffered contour, terminal reverse approach, and execution model.

To create a separate study, install Python `psutil`, then use `tools/run_study.py --exe ... --destination ...`. Its default schedule runs 1,900 queries sequentially, with one BRS reference and cyclic method order. The optional `--study external` and `--study ablation` each run 1,000 queries, including their BRS reference. It refuses to overwrite an existing output. All three single-branch ablations disable prefixes and recursion explicitly. The supplied records remain untouched.

## Layout

- `native/`: complete C++ planning, curve, collision, and timing implementation.
- `benchmark/`: original 100 JSON tasks, shared parameters, and input provenance.
- `config/`: frozen external settings, nine ablation definitions, and display names.
- `results/publication/`: authoritative records and numerical paper summaries.
- `results/evidence/`: original measured batches, validation, process logs, and frozen metadata.
- `repro/`: minimal source overlay for reconstructing the measured ablation executable.
- `tools/`: verification, aggregation, source reconstruction, and optional fresh-study runner.
- `experiments/hardware/`: hardware-experiment preparation; no field measurements are included.

[Planner mechanisms](docs/METHODS.md), [task/result format](docs/DATA_FORMAT.md), and [record provenance](docs/RESULTS.md) describe the artifact. [Third-party notices](THIRD_PARTY_NOTICES.md) preserve component licenses and attribution. No new blanket license is assigned to the authors' remaining code or benchmark.

<!-- BEGIN GENERATED CASE RESULTS -->

## Per-case results

All 100 tables are expanded below, with 19 rows each: BRS, nine external planners, and nine ablations. The BRS row appears once per case. The first ten rows correspond to Table 1; the remaining nine are BRS ablations. First and Plan are wall-clock times to the first complete feasible trajectory and final return. Execution = Move + Dwell; J adds the fixed extra-stop penalty. Stops exclude the common start/end rest states. Times and lengths are displayed to six decimals. Exact values, full paths, and search diagnostics are retained in [the 1,900 raw records](results/publication/queries.jsonl).

Success (incumbent) is a valid returned trajectory retained when a search budget is reached. Timeout, Branch-I budget, and Search exhausted are unsuccessful queries with the recorded reason; missing trajectory metrics are shown as —. Search exhaustion is not a proof of geometric infeasibility.

[#1](#case-1) · [#2](#case-2) · [#3](#case-3) · [#4](#case-4) · [#5](#case-5) · [#6](#case-6) · [#7](#case-7) · [#8](#case-8) · [#9](#case-9) · [#10](#case-10)

[#11](#case-11) · [#12](#case-12) · [#13](#case-13) · [#14](#case-14) · [#15](#case-15) · [#16](#case-16) · [#17](#case-17) · [#18](#case-18) · [#19](#case-19) · [#20](#case-20)

[#21](#case-21) · [#22](#case-22) · [#23](#case-23) · [#24](#case-24) · [#25](#case-25) · [#26](#case-26) · [#27](#case-27) · [#28](#case-28) · [#29](#case-29) · [#30](#case-30)

[#31](#case-31) · [#32](#case-32) · [#33](#case-33) · [#34](#case-34) · [#35](#case-35) · [#36](#case-36) · [#37](#case-37) · [#38](#case-38) · [#39](#case-39) · [#40](#case-40)

[#41](#case-41) · [#42](#case-42) · [#43](#case-43) · [#44](#case-44) · [#45](#case-45) · [#46](#case-46) · [#47](#case-47) · [#48](#case-48) · [#49](#case-49) · [#50](#case-50)

[#51](#case-51) · [#52](#case-52) · [#53](#case-53) · [#54](#case-54) · [#55](#case-55) · [#56](#case-56) · [#57](#case-57) · [#58](#case-58) · [#59](#case-59) · [#60](#case-60)

[#61](#case-61) · [#62](#case-62) · [#63](#case-63) · [#64](#case-64) · [#65](#case-65) · [#66](#case-66) · [#67](#case-67) · [#68](#case-68) · [#69](#case-69) · [#70](#case-70)

[#71](#case-71) · [#72](#case-72) · [#73](#case-73) · [#74](#case-74) · [#75](#case-75) · [#76](#case-76) · [#77](#case-77) · [#78](#case-78) · [#79](#case-79) · [#80](#case-80)

[#81](#case-81) · [#82](#case-82) · [#83](#case-83) · [#84](#case-84) · [#85](#case-85) · [#86](#case-86) · [#87](#case-87) · [#88](#case-88) · [#89](#case-89) · [#90](#case-90)

[#91](#case-91) · [#92](#case-92) · [#93](#case-93) · [#94](#case-94) · [#95](#case-95) · [#96](#case-96) · [#97](#case-97) · [#98](#case-98) · [#99](#case-99) · [#100](#case-100)

### Case #1

[Scene input](benchmark/case_001.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007607 | 0.008580 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| `HA*` | Success | 0.013269 | 0.013343 | 136.375573 | 70.513872 | 29.526587 | 100.040459 | 4 | 1 | 140.040459 |
| `CC-A*` | Success (incumbent) | 0.015147 | 0.265517 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| `BIAGT` | Success | 0.006548 | 0.006608 | 136.375573 | 70.513872 | 29.526587 | 100.040459 | 4 | 1 | 140.040459 |
| `RRT*-Connect` | Success | 0.006620 | 0.667513 | 123.500515 | 78.556156 | 29.526587 | 108.082743 | 4 | 1 | 148.082743 |
| `BiRRT-HC` | Success | 0.006287 | 0.932217 | 124.275813 | 88.012635 | 9.508862 | 97.521497 | 1 | 1 | 107.521497 |
| `CC-PRM` | Success | 0.007092 | 0.507693 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| `HA*+CG` | Success | 0.012861 | 0.779477 | 136.377725 | 72.171982 | 19.517724 | 91.689707 | 2 | 1 | 111.689707 |
| `HA*+LIOM` | Success | 0.012833 | 3.821832 | 137.020706 | 65.454052 | 13.448982 | 78.903034 | 1 | 1 | 88.903034 |
| `C-MINLP` | Success | 0.006141 | 3.008157 | 125.064070 | 76.220425 | 20.017724 | 96.238150 | 3 | 0 | 126.238150 |
| Uniform I-II-III | Success | 0.007232 | 0.008201 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Branch I only | Success | 0.007238 | 0.008228 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Branch II only | Success | 0.127716 | 0.260988 | 151.130506 | 74.028139 | 2.500000 | 76.528139 | 1 | 1 | 86.528139 |
| Branch III only | Success | 0.097426 | 0.219183 | 139.922851 | 81.034999 | 2.500000 | 83.534999 | 1 | 1 | 93.534999 |
| Uniform I-III-II | Success | 0.007239 | 0.008215 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Layered Branch I | Success | 0.007241 | 0.007304 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Two entrance classes | Success | 0.007200 | 0.008179 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| First-feasible Branch I | Success | 0.007287 | 0.007349 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Without prefixes | Success | 0.007287 | 0.008268 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |

### Case #2

[Scene input](benchmark/case_002.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.191421 | 0.449394 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |
| `HA*` | Success | 0.024545 | 0.024619 | 117.815265 | 74.750806 | 29.526587 | 104.277393 | 5 | 1 | 154.277393 |
| `CC-A*` | Success (incumbent) | 2.350495 | 2.603212 | 178.239277 | 126.705449 | 2.500000 | 129.205449 | 1 | 1 | 139.205449 |
| `BIAGT` | Success | 0.019598 | 0.019661 | 117.662924 | 69.694268 | 29.526587 | 99.220855 | 5 | 1 | 149.220855 |
| `RRT*-Connect` | Success | 0.014047 | 1.014286 | 122.027055 | 91.409805 | 59.053173 | 150.462978 | 9 | 1 | 240.462978 |
| `BiRRT-HC` | Success | 0.025889 | 1.040410 | 177.344186 | 144.891479 | 43.035449 | 187.926928 | 6 | 6 | 247.926928 |
| `CC-PRM` | Success | 0.213764 | 0.715315 | 155.261874 | 107.753292 | 5.000000 | 112.753292 | 2 | 2 | 132.753292 |
| `HA*+CG` | Success | 0.025824 | 3.026122 | 117.815265 | 74.750806 | 29.526587 | 104.277393 | 5 | 1 | 154.277393 |
| `HA*+LIOM` | Success | 0.025454 | 3.627271 | 117.970342 | 64.915618 | 10.093924 | 75.009542 | 1 | 1 | 85.009542 |
| `C-MINLP` | Success | 0.563436 | 4.133833 | 123.169242 | 52.257534 | 3.000702 | 55.258237 | 1 | 1 | 65.258237 |
| Uniform I-II-III | Success | 0.629104 | 1.003357 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |
| Branch I only | Branch-I budget | — | 0.254730 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.194795 | 0.681411 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |
| Branch III only | Success | 0.191708 | 0.406301 | 126.995051 | 74.176968 | 2.500000 | 76.676968 | 1 | 1 | 86.676968 |
| Uniform I-III-II | Success | 0.336250 | 0.426863 | 126.995051 | 74.176968 | 2.500000 | 76.676968 | 1 | 1 | 86.676968 |
| Layered Branch I | Success | 0.198299 | 0.466178 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |
| Two entrance classes | Success | 0.199889 | 0.476034 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |
| First-feasible Branch I | Success | 0.186609 | 0.438798 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |
| Without prefixes | Success | 0.185845 | 0.442767 | 127.279035 | 66.609569 | 2.500000 | 69.109569 | 1 | 1 | 79.109569 |

### Case #3

[Scene input](benchmark/case_003.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005708 | 0.012190 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |
| `HA*` | Success | 0.015157 | 0.015225 | 45.421367 | 35.973879 | 20.017724 | 55.991603 | 3 | 0 | 85.991603 |
| `CC-A*` | Success (incumbent) | 0.014172 | 0.264503 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |
| `BIAGT` | Success | 0.005014 | 0.005071 | 45.421367 | 35.973879 | 20.017724 | 55.991603 | 3 | 0 | 85.991603 |
| `RRT*-Connect` | Success | 0.004977 | 1.011456 | 45.421367 | 35.973879 | 20.017724 | 55.991603 | 3 | 0 | 85.991603 |
| `BiRRT-HC` | Success | 0.005427 | 1.014156 | 45.538979 | 45.155451 | 0.000000 | 45.155451 | 0 | 0 | 45.155451 |
| `CC-PRM` | Success | 0.007032 | 0.507394 | 45.664192 | 37.733250 | 0.000000 | 37.733250 | 0 | 0 | 37.733250 |
| `HA*+CG` | Success | 0.013761 | 0.314299 | 45.425860 | 36.431678 | 10.008862 | 46.440540 | 1 | 0 | 56.440540 |
| `HA*+LIOM` | Success | 0.013439 | 1.438761 | 45.485720 | 28.946081 | 4.842008 | 33.788089 | 0 | 0 | 33.788089 |
| `C-MINLP` | Success | 0.006016 | 0.345915 | 45.943682 | 26.400470 | 0.508211 | 26.908681 | 0 | 0 | 26.908681 |
| Uniform I-II-III | Success | 0.005698 | 0.012191 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |
| Branch I only | Success | 0.008038 | 0.016590 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |
| Branch II only | Search exhausted | — | 6.564727 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.015032 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.005917 | 0.016155 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |
| Layered Branch I | Success | 0.005813 | 0.005865 | 45.664156 | 37.739165 | 0.000000 | 37.739165 | 0 | 0 | 37.739165 |
| Two entrance classes | Success | 0.005772 | 0.012295 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |
| First-feasible Branch I | Success | 0.005655 | 0.005701 | 45.664156 | 37.739165 | 0.000000 | 37.739165 | 0 | 0 | 37.739165 |
| Without prefixes | Success | 0.005653 | 0.012217 | 45.960540 | 28.239373 | 0.000000 | 28.239373 | 0 | 0 | 28.239373 |

### Case #4

[Scene input](benchmark/case_004.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.337589 | 0.503688 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |
| `HA*` | Success | 0.015383 | 0.015457 | 68.953618 | 41.963524 | 29.026587 | 70.990111 | 3 | 1 | 100.990111 |
| `CC-A*` | Success (incumbent) | 0.677301 | 0.928100 | 71.131925 | 81.112587 | 2.500000 | 83.612587 | 1 | 1 | 93.612587 |
| `BIAGT` | Success | 0.006960 | 0.007012 | 68.208563 | 48.124132 | 29.526587 | 77.650719 | 4 | 1 | 117.650719 |
| `RRT*-Connect` | Success | 0.008173 | 1.015419 | 67.408908 | 48.858273 | 29.526587 | 78.384860 | 4 | 1 | 118.384860 |
| `BiRRT-HC` | Success | 0.007078 | 1.023663 | 67.543870 | 57.042051 | 9.508862 | 66.550913 | 1 | 1 | 76.550913 |
| `CC-PRM` | Success | 0.008274 | 0.509482 | 71.610602 | 55.382744 | 2.500000 | 57.882744 | 1 | 1 | 67.882744 |
| `HA*+CG` | Success | 0.015494 | 0.142659 | 68.953618 | 41.963524 | 29.026587 | 70.990111 | 3 | 1 | 100.990111 |
| `HA*+LIOM` | Success | 0.017483 | 1.965386 | 68.647786 | 44.996514 | 10.939492 | 55.936005 | 1 | 1 | 65.936005 |
| `C-MINLP` | Success | 0.021482 | 2.301290 | 110.808559 | 45.163769 | 4.761667 | 49.925436 | 1 | 1 | 59.925436 |
| Uniform I-II-III | Success | 0.344508 | 0.513658 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |
| Branch I only | Search exhausted | — | 0.011761 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.589398 | 0.897836 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |
| Branch III only | Success | 0.284132 | 0.442397 | 76.350964 | 51.504031 | 2.500000 | 54.004031 | 1 | 1 | 64.004031 |
| Uniform I-III-II | Success | 0.190480 | 0.360525 | 76.350964 | 51.504031 | 2.500000 | 54.004031 | 1 | 1 | 64.004031 |
| Layered Branch I | Success | 0.352438 | 0.531801 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |
| Two entrance classes | Success | 0.355150 | 0.529580 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |
| First-feasible Branch I | Success | 0.355704 | 0.530253 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |
| Without prefixes | Success | 0.353576 | 0.524753 | 78.697091 | 53.321647 | 2.500000 | 55.821647 | 1 | 1 | 65.821647 |

### Case #5

[Scene input](benchmark/case_005.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.335789 | 0.496917 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |
| `HA*` | Success | 0.015784 | 0.015873 | 70.578484 | 49.475766 | 29.526587 | 79.002353 | 4 | 1 | 119.002353 |
| `CC-A*` | Success (incumbent) | 0.255878 | 0.506584 | 76.829437 | 78.664631 | 2.500000 | 81.164631 | 1 | 1 | 91.164631 |
| `BIAGT` | Success | 0.007296 | 0.007353 | 70.578484 | 49.475766 | 29.526587 | 79.002353 | 4 | 1 | 119.002353 |
| `RRT*-Connect` | Success | 0.007549 | 1.023431 | 68.884153 | 50.750667 | 29.526587 | 80.277253 | 4 | 1 | 120.277253 |
| `BiRRT-HC` | Success | 0.009778 | 1.024334 | 69.133594 | 60.298963 | 9.508862 | 69.807825 | 1 | 1 | 79.807825 |
| `CC-PRM` | Success | 0.008576 | 0.510606 | 73.323414 | 59.041850 | 2.500000 | 61.541850 | 1 | 1 | 71.541850 |
| `HA*+CG` | Success | 0.015934 | 0.501858 | 70.580539 | 49.792638 | 19.517724 | 69.310362 | 2 | 1 | 89.310362 |
| `HA*+LIOM` | Success | 0.016590 | 2.462831 | 71.121599 | 41.521932 | 13.899665 | 55.421597 | 1 | 1 | 65.421597 |
| `C-MINLP` | Success | 0.277340 | 0.829871 | 73.931572 | 38.892199 | 6.350033 | 45.242232 | 1 | 1 | 55.242232 |
| Uniform I-II-III | Success | 0.342670 | 0.498833 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |
| Branch I only | Search exhausted | — | 0.011722 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.326567 | 0.482693 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |
| Branch III only | Success | 0.181332 | 0.343873 | 83.480488 | 51.175116 | 2.500000 | 53.675116 | 1 | 1 | 63.675116 |
| Uniform I-III-II | Success | 0.185478 | 0.346928 | 83.480488 | 51.175116 | 2.500000 | 53.675116 | 1 | 1 | 63.675116 |
| Layered Branch I | Success | 0.347998 | 0.514906 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |
| Two entrance classes | Success | 0.349393 | 0.516905 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |
| First-feasible Branch I | Success | 0.344595 | 0.515296 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |
| Without prefixes | Success | 0.356122 | 0.529668 | 79.488792 | 53.969175 | 2.500000 | 56.469175 | 1 | 1 | 66.469175 |

### Case #6

[Scene input](benchmark/case_006.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.187851 | 0.217443 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |
| `HA*` | Success | 0.014294 | 0.014359 | 67.191563 | 44.070090 | 29.026587 | 73.096677 | 3 | 1 | 103.096677 |
| `CC-A*` | Success (incumbent) | 0.459146 | 0.709720 | 69.953675 | 69.017785 | 2.500000 | 71.517785 | 1 | 1 | 81.517785 |
| `BIAGT` | Success | 0.007583 | 0.007633 | 67.191563 | 44.070090 | 29.026587 | 73.096677 | 3 | 1 | 103.096677 |
| `RRT*-Connect` | Success | 0.006611 | 1.011700 | 67.165592 | 47.468772 | 29.526587 | 76.995359 | 4 | 1 | 116.995359 |
| `BiRRT-HC` | Success | 0.006940 | 1.012527 | 67.177255 | 54.775177 | 9.508862 | 64.284039 | 1 | 1 | 74.284039 |
| `CC-PRM` | Success | 0.007091 | 0.508623 | 71.122569 | 50.288544 | 2.500000 | 52.788544 | 1 | 1 | 62.788544 |
| `HA*+CG` | Success | 0.014294 | 0.466648 | 67.191563 | 44.070090 | 29.026587 | 73.096677 | 3 | 1 | 103.096677 |
| `HA*+LIOM` | Success | 0.015911 | 2.314748 | 67.604772 | 48.928184 | 13.558977 | 62.487161 | 1 | 1 | 72.487161 |
| `C-MINLP` | Success | 0.621315 | 1.181816 | 72.614032 | 39.935237 | 3.567952 | 43.503189 | 1 | 1 | 53.503189 |
| Uniform I-II-III | Success | 0.439021 | 0.468088 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |
| Branch I only | Branch-I budget | — | 0.254509 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.185585 | 0.213981 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |
| Branch III only | Success | 0.145137 | 0.193779 | 77.805499 | 55.286958 | 2.500000 | 57.786958 | 1 | 1 | 67.786958 |
| Uniform I-III-II | Success | 0.340376 | 0.357268 | 77.805499 | 55.286958 | 2.500000 | 57.786958 | 1 | 1 | 67.786958 |
| Layered Branch I | Success | 0.195382 | 0.225477 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |
| Two entrance classes | Success | 0.198968 | 0.227789 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |
| First-feasible Branch I | Success | 0.196564 | 0.225590 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |
| Without prefixes | Success | 0.197778 | 0.227533 | 78.613899 | 55.677850 | 2.500000 | 58.177850 | 1 | 1 | 68.177850 |

### Case #7

[Scene input](benchmark/case_007.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.004104 | 0.008650 | 93.895781 | 51.221348 | 0.000000 | 51.221348 | 0 | 0 | 51.221348 |
| `HA*` | Success | 0.007121 | 0.007169 | 93.895598 | 56.060008 | 20.017724 | 76.077733 | 3 | 0 | 106.077733 |
| `CC-A*` | Success | 0.012055 | 0.130865 | 93.895868 | 50.376605 | 0.000000 | 50.376605 | 0 | 0 | 50.376605 |
| `BIAGT` | Success | 0.003202 | 0.003240 | 93.895598 | 56.060008 | 20.017724 | 76.077733 | 3 | 0 | 106.077733 |
| `RRT*-Connect` | Success | 0.003148 | 0.456345 | 93.895598 | 56.060008 | 20.017724 | 76.077733 | 3 | 0 | 106.077733 |
| `BiRRT-HC` | Success | 0.003222 | 0.635596 | 93.895762 | 52.038570 | 0.000000 | 52.038570 | 0 | 0 | 52.038570 |
| `CC-PRM` | Success | 0.003507 | 0.504099 | 93.895929 | 50.376692 | 0.000000 | 50.376692 | 0 | 0 | 50.376692 |
| `HA*+CG` | Success | 0.007245 | 0.395369 | 94.047861 | 61.741341 | 10.008862 | 71.750204 | 1 | 0 | 81.750204 |
| `HA*+LIOM` | Success | 0.007108 | 2.710759 | 93.897898 | 50.377633 | 0.576261 | 50.953893 | 0 | 0 | 50.953893 |
| `C-MINLP` | Success | 0.003443 | 2.218205 | 93.895598 | 56.060008 | 20.017724 | 76.077733 | 3 | 0 | 106.077733 |
| Uniform I-II-III | Success | 0.004109 | 0.008868 | 93.895781 | 51.221348 | 0.000000 | 51.221348 | 0 | 0 | 51.221348 |
| Branch I only | Success | 0.003914 | 0.008549 | 93.895781 | 51.221348 | 0.000000 | 51.221348 | 0 | 0 | 51.221348 |
| Branch II only | Success | 0.165851 | 0.292961 | 176.509726 | 84.237082 | 2.500000 | 86.737082 | 1 | 1 | 96.737082 |
| Branch III only | Success | 0.032513 | 0.099505 | 109.894975 | 63.352400 | 2.500000 | 65.852400 | 1 | 1 | 75.852400 |
| Uniform I-III-II | Success | 0.004057 | 0.008720 | 93.895781 | 51.221348 | 0.000000 | 51.221348 | 0 | 0 | 51.221348 |
| Layered Branch I | Success | 0.004170 | 0.004214 | 93.895734 | 53.613409 | 0.000000 | 53.613409 | 0 | 0 | 53.613409 |
| Two entrance classes | Success | 0.004105 | 0.008867 | 93.895781 | 51.221348 | 0.000000 | 51.221348 | 0 | 0 | 51.221348 |
| First-feasible Branch I | Success | 0.004001 | 0.004038 | 93.895734 | 53.613409 | 0.000000 | 53.613409 | 0 | 0 | 53.613409 |
| Without prefixes | Success | 0.004125 | 0.008909 | 93.895781 | 51.221348 | 0.000000 | 51.221348 | 0 | 0 | 51.221348 |

### Case #8

[Scene input](benchmark/case_008.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.457802 | 0.705565 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |
| `HA*` | Success | 0.023610 | 0.023685 | 97.231724 | 60.995356 | 29.526587 | 90.521943 | 4 | 1 | 130.521943 |
| `CC-A*` | Success (incumbent) | 0.085280 | 0.335596 | 149.185692 | 99.124224 | 2.500000 | 101.624224 | 1 | 1 | 111.624224 |
| `BIAGT` | Success | 0.011240 | 0.011288 | 97.231724 | 60.995356 | 29.526587 | 90.521943 | 4 | 1 | 130.521943 |
| `RRT*-Connect` | Success | 0.012008 | 1.030449 | 97.167587 | 62.397631 | 29.526587 | 91.924217 | 4 | 1 | 131.924217 |
| `BiRRT-HC` | Success | 0.011453 | 1.026659 | 97.197772 | 68.235176 | 9.508862 | 77.744038 | 1 | 1 | 87.744038 |
| `CC-PRM` | Success | 0.039705 | 0.541324 | 113.082957 | 78.853992 | 2.500000 | 81.353992 | 1 | 1 | 91.353992 |
| `HA*+CG` | Success | 0.023886 | 2.390338 | 97.404053 | 63.946092 | 19.517724 | 83.463817 | 2 | 1 | 103.463817 |
| `HA*+LIOM` | Success | 0.024077 | 3.414255 | 97.314000 | 55.465760 | 14.393642 | 69.859402 | 1 | 1 | 79.859402 |
| `C-MINLP` | Success | 0.330026 | 9.334191 | 112.289323 | 62.359088 | 25.203071 | 87.562159 | 4 | 1 | 127.562159 |
| Uniform I-II-III | Success | 0.512814 | 0.773453 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |
| Branch I only | Search exhausted | — | 0.025884 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.629816 | 1.074546 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |
| Branch III only | Success | 0.211846 | 0.449226 | 110.312749 | 58.455703 | 2.500000 | 60.955703 | 1 | 1 | 70.955703 |
| Uniform I-III-II | Success | 0.251709 | 0.510123 | 110.312749 | 58.455703 | 2.500000 | 60.955703 | 1 | 1 | 70.955703 |
| Layered Branch I | Success | 0.484455 | 0.743180 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |
| Two entrance classes | Success | 0.459466 | 0.707434 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |
| First-feasible Branch I | Success | 0.481700 | 0.745104 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |
| Without prefixes | Success | 0.480037 | 0.739373 | 106.386163 | 61.057157 | 2.500000 | 63.557157 | 1 | 1 | 73.557157 |

### Case #9

[Scene input](benchmark/case_009.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007123 | 0.007693 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| `HA*` | Success | 0.016668 | 0.016732 | 86.938008 | 52.313789 | 29.526587 | 81.840375 | 4 | 1 | 121.840375 |
| `CC-A*` | Success (incumbent) | 0.015615 | 0.265955 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| `BIAGT` | Success | 0.010330 | 0.010379 | 86.938008 | 52.313789 | 29.526587 | 81.840375 | 4 | 1 | 121.840375 |
| `RRT*-Connect` | Success | 0.008653 | 1.010549 | 81.101945 | 56.021327 | 41.035449 | 97.056776 | 5 | 4 | 147.056776 |
| `BiRRT-HC` | Success | 0.037136 | 1.050878 | 84.822996 | 86.425958 | 12.008862 | 98.434820 | 2 | 2 | 118.434820 |
| `CC-PRM` | Success | 0.008603 | 0.509470 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| `HA*+CG` | Success | 0.016676 | 0.462061 | 86.940428 | 52.392762 | 19.517724 | 71.910487 | 2 | 1 | 91.910487 |
| `HA*+LIOM` | Success | 0.016880 | 2.894143 | 88.857534 | 43.726178 | 12.282143 | 56.008321 | 1 | 1 | 66.008321 |
| `C-MINLP` | Success | 0.045489 | 0.768184 | 101.805692 | 42.487340 | 2.500000 | 44.987340 | 1 | 1 | 54.987340 |
| Uniform I-II-III | Success | 0.007480 | 0.008075 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| Branch I only | Success | 0.007182 | 0.007780 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| Branch II only | Success | 0.470174 | 0.794476 | 85.464991 | 57.313266 | 2.500000 | 59.813266 | 1 | 1 | 69.813266 |
| Branch III only | Success | 0.073293 | 0.254576 | 90.498852 | 61.044106 | 2.500000 | 63.544106 | 1 | 1 | 73.544106 |
| Uniform I-III-II | Success | 0.007270 | 0.007850 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| Layered Branch I | Success | 0.007372 | 0.007431 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| Two entrance classes | Success | 0.007259 | 0.007842 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| First-feasible Branch I | Success | 0.007838 | 0.007895 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |
| Without prefixes | Success | 0.007402 | 0.008002 | 61.712867 | 46.584796 | 0.000000 | 46.584796 | 0 | 0 | 46.584796 |

### Case #10

[Scene input](benchmark/case_010.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.445645 | 0.658922 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| `HA*` | Success | 0.021414 | 0.021486 | 66.954452 | 50.355703 | 29.526587 | 79.882290 | 4 | 1 | 119.882290 |
| `CC-A*` | Success (incumbent) | 1.673440 | 1.925061 | 73.317936 | 78.439592 | 2.500000 | 80.939592 | 1 | 1 | 90.939592 |
| `BIAGT` | Success | 0.008532 | 0.008588 | 66.954452 | 50.355703 | 29.526587 | 79.882290 | 4 | 1 | 119.882290 |
| `RRT*-Connect` | Success | 0.008808 | 1.009970 | 66.954452 | 50.355703 | 29.526587 | 79.882290 | 4 | 1 | 119.882290 |
| `BiRRT-HC` | Success | 0.009927 | 1.016137 | 67.603267 | 58.262777 | 9.508862 | 67.771639 | 1 | 1 | 77.771639 |
| `CC-PRM` | Success | 0.009539 | 0.514408 | 72.049024 | 58.166199 | 2.500000 | 60.666199 | 1 | 1 | 70.666199 |
| `HA*+CG` | Success | 0.019803 | 0.547169 | 66.954490 | 56.666977 | 19.517724 | 76.184702 | 2 | 1 | 96.184702 |
| `HA*+LIOM` | Success | 0.020238 | 2.321487 | 67.834828 | 51.432306 | 13.579130 | 65.011437 | 1 | 1 | 75.011437 |
| `C-MINLP` | Timeout | — | 9.810852 | — | — | — | — | — | — | — |
| Uniform I-II-III | Success | 0.483119 | 0.708441 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| Branch I only | Search exhausted | — | 0.015621 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 4.582044 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.285568 | 0.533324 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| Uniform I-III-II | Success | 0.220247 | 0.449154 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| Layered Branch I | Success | 0.456462 | 0.685307 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| Two entrance classes | Success | 0.456831 | 0.687025 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| First-feasible Branch I | Success | 0.480150 | 0.706483 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |
| Without prefixes | Success | 0.481747 | 0.708087 | 82.407194 | 51.981322 | 2.500000 | 54.481322 | 1 | 1 | 64.481322 |

### Case #11

[Scene input](benchmark/case_011.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006064 | 0.006121 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| `HA*` | Success | 0.013566 | 0.013632 | 47.799481 | 37.614564 | 20.017724 | 57.632289 | 3 | 0 | 87.632289 |
| `CC-A*` | Success (incumbent) | 0.015080 | 0.265473 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| `BIAGT` | Success | 0.005870 | 0.005933 | 47.799481 | 37.614564 | 20.017724 | 57.632289 | 3 | 0 | 87.632289 |
| `RRT*-Connect` | Success | 0.005282 | 1.012903 | 47.799481 | 37.614564 | 20.017724 | 57.632289 | 3 | 0 | 87.632289 |
| `BiRRT-HC` | Success | 0.006436 | 1.006701 | 48.263434 | 47.451804 | 0.000000 | 47.451804 | 0 | 0 | 47.451804 |
| `CC-PRM` | Success | 0.005719 | 0.507571 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| `HA*+CG` | Success | 0.013588 | 0.559710 | 47.801723 | 38.233472 | 10.008862 | 48.242334 | 1 | 0 | 58.242334 |
| `HA*+LIOM` | Success | 0.013680 | 1.597869 | 48.234202 | 31.827931 | 4.490308 | 36.318239 | 0 | 0 | 36.318239 |
| `C-MINLP` | Success | 0.006782 | 0.461940 | 48.181836 | 30.833591 | 4.380616 | 35.214208 | 0 | 0 | 35.214208 |
| Uniform I-II-III | Success | 0.005990 | 0.006037 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| Branch I only | Success | 0.005985 | 0.006030 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| Branch II only | Search exhausted | — | 5.281875 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.012308 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.005999 | 0.006045 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| Layered Branch I | Success | 0.006055 | 0.006104 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| Two entrance classes | Success | 0.005958 | 0.006006 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| First-feasible Branch I | Success | 0.005948 | 0.005993 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |
| Without prefixes | Success | 0.005929 | 0.005970 | 48.864687 | 39.270857 | 0.000000 | 39.270857 | 0 | 0 | 39.270857 |

### Case #12

[Scene input](benchmark/case_012.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.014916 | 0.038892 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |
| `HA*` | Success | 0.022414 | 0.022481 | 82.474845 | 54.887144 | 29.526587 | 84.413730 | 4 | 1 | 124.413730 |
| `CC-A*` | Success (incumbent) | 0.027439 | 0.277794 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |
| `BIAGT` | Success | 0.009729 | 0.009782 | 82.474845 | 54.887144 | 29.526587 | 84.413730 | 4 | 1 | 124.413730 |
| `RRT*-Connect` | Success | 0.012301 | 1.031025 | 92.954251 | 69.548994 | 48.544311 | 118.093305 | 6 | 3 | 178.093305 |
| `BiRRT-HC` | Success | 0.020735 | 1.024275 | 108.414159 | 83.524766 | 19.017724 | 102.542491 | 2 | 2 | 122.542491 |
| `CC-PRM` | Success | 0.024383 | 0.532089 | 113.130639 | 86.297545 | 7.500000 | 93.797545 | 3 | 3 | 123.797545 |
| `HA*+CG` | Success | 0.022269 | 1.032581 | 82.477101 | 55.931439 | 19.517724 | 75.449163 | 2 | 1 | 95.449163 |
| `HA*+LIOM` | Success | 0.024278 | 2.912775 | 84.052845 | 53.473704 | 11.960215 | 65.433918 | 1 | 1 | 75.433918 |
| `C-MINLP` | Success | 0.012269 | 3.404047 | 107.148203 | 67.288886 | 20.017724 | 87.306610 | 3 | 0 | 117.306610 |
| Uniform I-II-III | Success | 0.013692 | 0.037508 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |
| Branch I only | Success | 0.013445 | 0.037375 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |
| Branch II only | Success | 0.628798 | 1.051646 | 99.535468 | 55.442018 | 2.500000 | 57.942018 | 1 | 1 | 67.942018 |
| Branch III only | Success | 0.189584 | 0.416758 | 93.266177 | 55.192541 | 2.500000 | 57.692541 | 1 | 1 | 67.692541 |
| Uniform I-III-II | Success | 0.014004 | 0.040377 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |
| Layered Branch I | Success | 0.013905 | 0.013971 | 111.495154 | 71.711680 | 0.000000 | 71.711680 | 0 | 0 | 71.711680 |
| Two entrance classes | Success | 0.013899 | 0.038332 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |
| First-feasible Branch I | Success | 0.013832 | 0.013894 | 111.495154 | 71.711680 | 0.000000 | 71.711680 | 0 | 0 | 71.711680 |
| Without prefixes | Success | 0.013494 | 0.037638 | 115.837070 | 63.232773 | 0.000000 | 63.232773 | 0 | 0 | 63.232773 |

### Case #13

[Scene input](benchmark/case_013.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006221 | 0.015320 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |
| `HA*` | Success | 0.007860 | 0.007920 | 113.539730 | 60.715370 | 29.526587 | 90.241956 | 4 | 1 | 130.241956 |
| `CC-A*` | Success | 0.011632 | 0.247492 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |
| `BIAGT` | Success | 0.003849 | 0.003889 | 113.539730 | 60.715370 | 29.526587 | 90.241956 | 4 | 1 | 130.241956 |
| `RRT*-Connect` | Success | 0.003751 | 0.433727 | 113.536132 | 69.410527 | 29.526587 | 98.937113 | 4 | 1 | 138.937113 |
| `BiRRT-HC` | Success | 0.004235 | 0.659351 | 113.541518 | 71.838226 | 9.508862 | 81.347088 | 1 | 1 | 91.347088 |
| `CC-PRM` | Success | 0.004167 | 0.504483 | 117.457750 | 72.707986 | 2.500000 | 75.207986 | 1 | 1 | 85.207986 |
| `HA*+CG` | Success | 0.011191 | 0.663116 | 113.632947 | 64.478471 | 19.517724 | 83.996195 | 2 | 1 | 103.996195 |
| `HA*+LIOM` | Success | 0.008220 | 2.847231 | 114.938338 | 57.153376 | 8.881706 | 66.035082 | 1 | 1 | 76.035082 |
| `C-MINLP` | Success | 0.007482 | 3.247944 | 146.599710 | 68.647930 | 25.203071 | 93.851001 | 4 | 1 | 133.851001 |
| Uniform I-II-III | Success | 0.006276 | 0.014984 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |
| Branch I only | Success | 0.005869 | 0.014586 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |
| Branch II only | Success | 0.143244 | 0.227201 | 123.125204 | 61.568309 | 2.500000 | 64.068309 | 1 | 1 | 74.068309 |
| Branch III only | Success | 0.087138 | 0.165222 | 122.614329 | 70.852554 | 2.500000 | 73.352554 | 1 | 1 | 83.352554 |
| Uniform I-III-II | Success | 0.006031 | 0.015056 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |
| Layered Branch I | Success | 0.006120 | 0.006160 | 155.501057 | 93.384414 | 0.000000 | 93.384414 | 0 | 0 | 93.384414 |
| Two entrance classes | Success | 0.005997 | 0.015016 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |
| First-feasible Branch I | Success | 0.006136 | 0.006178 | 155.501057 | 93.384414 | 0.000000 | 93.384414 | 0 | 0 | 93.384414 |
| Without prefixes | Success | 0.006070 | 0.015173 | 159.463204 | 84.992441 | 0.000000 | 84.992441 | 0 | 0 | 84.992441 |

### Case #14

[Scene input](benchmark/case_014.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006414 | 0.013001 | 45.978659 | 29.310149 | 0.000000 | 29.310149 | 0 | 0 | 29.310149 |
| `HA*` | Success | 0.013688 | 0.013755 | 45.795361 | 35.002641 | 20.017724 | 55.020366 | 3 | 0 | 85.020366 |
| `CC-A*` | Success (incumbent) | 0.015548 | 0.265855 | 46.041792 | 26.449588 | 0.000000 | 26.449588 | 0 | 0 | 26.449588 |
| `BIAGT` | Success | 0.005777 | 0.005837 | 45.795361 | 35.002641 | 20.017724 | 55.020366 | 3 | 0 | 85.020366 |
| `RRT*-Connect` | Success | 0.006054 | 0.973216 | 45.795361 | 35.002641 | 20.017724 | 55.020366 | 3 | 0 | 85.020366 |
| `BiRRT-HC` | Success | 0.005484 | 1.020756 | 45.844217 | 41.505151 | 0.000000 | 41.505151 | 0 | 0 | 41.505151 |
| `CC-PRM` | Success | 0.005997 | 0.508415 | 45.892315 | 34.350072 | 0.000000 | 34.350072 | 0 | 0 | 34.350072 |
| `HA*+CG` | Success | 0.013771 | 0.267994 | 45.819231 | 34.621559 | 10.008862 | 44.630421 | 1 | 0 | 54.630421 |
| `HA*+LIOM` | Success | 0.014989 | 1.566622 | 45.878679 | 31.198411 | 1.828634 | 33.027045 | 0 | 0 | 33.027045 |
| `C-MINLP` | Success | 0.006820 | 1.472273 | 45.795361 | 35.002641 | 20.017724 | 55.020366 | 3 | 0 | 85.020366 |
| Uniform I-II-III | Success | 0.006108 | 0.012799 | 45.978659 | 29.310149 | 0.000000 | 29.310149 | 0 | 0 | 29.310149 |
| Branch I only | Success | 0.005873 | 0.012336 | 45.978659 | 29.310149 | 0.000000 | 29.310149 | 0 | 0 | 29.310149 |
| Branch II only | Search exhausted | — | 5.731827 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.012228 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.006114 | 0.012705 | 45.978659 | 29.310149 | 0.000000 | 29.310149 | 0 | 0 | 29.310149 |
| Layered Branch I | Success | 0.006038 | 0.006089 | 45.891386 | 35.477635 | 0.000000 | 35.477635 | 0 | 0 | 35.477635 |
| Two entrance classes | Success | 0.006293 | 0.013007 | 45.978659 | 29.310149 | 0.000000 | 29.310149 | 0 | 0 | 29.310149 |
| First-feasible Branch I | Success | 0.006000 | 0.006051 | 45.891386 | 35.477635 | 0.000000 | 35.477635 | 0 | 0 | 35.477635 |
| Without prefixes | Success | 0.005914 | 0.012538 | 45.978659 | 29.310149 | 0.000000 | 29.310149 | 0 | 0 | 29.310149 |

### Case #15

[Scene input](benchmark/case_015.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007828 | 0.008190 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| `HA*` | Success | 0.021324 | 0.021425 | 124.866798 | 75.849705 | 34.711933 | 110.561637 | 6 | 2 | 170.561637 |
| `CC-A*` | Success (incumbent) | 0.014588 | 0.265008 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| `BIAGT` | Success | 0.010109 | 0.010177 | 106.508773 | 66.917921 | 20.017724 | 86.935645 | 3 | 0 | 116.935645 |
| `RRT*-Connect` | Success | 0.008708 | 0.811763 | 122.743443 | 101.610441 | 97.088622 | 198.699063 | 13 | 4 | 328.699063 |
| `BiRRT-HC` | Success | 0.018210 | 0.862017 | 143.817871 | 123.863735 | 29.017724 | 152.881460 | 6 | 6 | 212.881460 |
| `CC-PRM` | Success | 0.084853 | 0.585755 | 160.061173 | 136.581033 | 15.000000 | 151.581033 | 6 | 6 | 211.581033 |
| `HA*+CG` | Success | 0.021375 | 2.399403 | 125.095635 | 77.886505 | 21.860398 | 99.746902 | 3 | 2 | 129.746902 |
| `HA*+LIOM` | Success | 0.022083 | 3.931099 | 125.039243 | 67.828034 | 17.075939 | 84.903974 | 2 | 2 | 104.903974 |
| `C-MINLP` | Success | 0.008497 | 2.761146 | 109.891521 | 58.374463 | 1.196480 | 59.570944 | 0 | 0 | 59.570944 |
| Uniform I-II-III | Success | 0.008051 | 0.008420 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| Branch I only | Success | 0.007947 | 0.008342 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| Branch II only | Search exhausted | — | 2.253066 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.083957 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.008181 | 0.008562 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| Layered Branch I | Success | 0.008072 | 0.008137 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| Two entrance classes | Success | 0.007751 | 0.008109 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| First-feasible Branch I | Success | 0.007807 | 0.007863 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |
| Without prefixes | Success | 0.007806 | 0.008163 | 111.636456 | 61.096849 | 0.000000 | 61.096849 | 0 | 0 | 61.096849 |

### Case #16

[Scene input](benchmark/case_016.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006646 | 0.013563 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| `HA*` | Success | 0.011456 | 0.011524 | 125.565824 | 67.663744 | 29.526587 | 97.190331 | 4 | 1 | 137.190331 |
| `CC-A*` | Success (incumbent) | 0.012062 | 0.262395 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| `BIAGT` | Success | 0.007222 | 0.007273 | 125.565824 | 67.663744 | 29.526587 | 97.190331 | 4 | 1 | 137.190331 |
| `RRT*-Connect` | Success | 0.005785 | 0.647974 | 112.197990 | 72.899592 | 29.526587 | 102.426178 | 4 | 1 | 142.426178 |
| `BiRRT-HC` | Success | 0.006520 | 0.713516 | 112.974433 | 82.345257 | 9.508862 | 91.854119 | 1 | 1 | 101.854119 |
| `CC-PRM` | Success | 0.005905 | 0.506393 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| `HA*+CG` | Success | 0.012452 | 0.695347 | 125.568095 | 69.266193 | 19.517724 | 88.783918 | 2 | 1 | 108.783918 |
| `HA*+LIOM` | Success | 0.011517 | 3.461622 | 127.159879 | 62.978054 | 11.317175 | 74.295229 | 1 | 1 | 84.295229 |
| `C-MINLP` | Success | 0.005732 | 2.788258 | 113.818117 | 70.607468 | 20.017724 | 90.625193 | 3 | 0 | 120.625193 |
| Uniform I-II-III | Success | 0.007494 | 0.014687 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| Branch I only | Success | 0.007587 | 0.015547 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| Branch II only | Success | 0.155652 | 0.307303 | 140.931187 | 71.465688 | 2.500000 | 73.965688 | 1 | 1 | 83.965688 |
| Branch III only | Success | 0.117191 | 0.250649 | 128.788811 | 75.240345 | 2.500000 | 77.740345 | 1 | 1 | 87.740345 |
| Uniform I-III-II | Success | 0.007102 | 0.014069 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| Layered Branch I | Success | 0.007093 | 0.007188 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| Two entrance classes | Success | 0.006848 | 0.013997 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| First-feasible Branch I | Success | 0.006881 | 0.006970 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |
| Without prefixes | Success | 0.007155 | 0.014337 | 116.742274 | 74.175700 | 0.000000 | 74.175700 | 0 | 0 | 74.175700 |

### Case #17

[Scene input](benchmark/case_017.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.058165 | 0.072342 | 94.816048 | 62.611397 | 0.000000 | 62.611397 | 0 | 0 | 62.611397 |
| `HA*` | Success | 0.024270 | 0.024355 | 94.124774 | 61.482578 | 25.203071 | 86.685649 | 4 | 0 | 126.685649 |
| `CC-A*` | Success (incumbent) | 0.109347 | 0.359645 | 94.924954 | 61.074197 | 0.000000 | 61.074197 | 0 | 0 | 61.074197 |
| `BIAGT` | Success | 0.013265 | 0.013325 | 93.761017 | 61.830666 | 20.017724 | 81.848390 | 4 | 0 | 121.848390 |
| `RRT*-Connect` | Success | 0.009217 | 1.012482 | 94.719194 | 66.619339 | 30.026587 | 96.645926 | 5 | 0 | 146.645926 |
| `BiRRT-HC` | Success | 0.016423 | 1.031401 | 135.385084 | 98.706183 | 21.517724 | 120.223908 | 3 | 3 | 150.223908 |
| `CC-PRM` | Success | 0.047931 | 0.548141 | 99.656790 | 75.036301 | 0.000000 | 75.036301 | 0 | 0 | 75.036301 |
| `HA*+CG` | Success | 0.025044 | 3.025331 | 94.124774 | 61.482578 | 25.203071 | 86.685649 | 4 | 0 | 126.685649 |
| `HA*+LIOM` | Success | 0.024273 | 3.049763 | 94.078930 | 52.050138 | 2.515952 | 54.566091 | 0 | 0 | 54.566091 |
| `C-MINLP` | Success | 0.011756 | 2.873864 | 93.694068 | 50.275663 | 0.000000 | 50.275663 | 0 | 0 | 50.275663 |
| Uniform I-II-III | Success | 0.058426 | 0.075091 | 94.816048 | 62.611397 | 0.000000 | 62.611397 | 0 | 0 | 62.611397 |
| Branch I only | Success | 0.096071 | 0.110738 | 94.816048 | 62.611397 | 0.000000 | 62.611397 | 0 | 0 | 62.611397 |
| Branch II only | Search exhausted | — | 5.321682 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.211834 | 0.722563 | 126.114502 | 77.680464 | 2.500000 | 80.180464 | 1 | 1 | 90.180464 |
| Uniform I-III-II | Success | 0.059305 | 0.074831 | 94.816048 | 62.611397 | 0.000000 | 62.611397 | 0 | 0 | 62.611397 |
| Layered Branch I | Success | 0.015129 | 0.015178 | 95.726333 | 86.446603 | 0.000000 | 86.446603 | 0 | 0 | 86.446603 |
| Two entrance classes | Success | 0.056977 | 0.071283 | 94.816048 | 62.611397 | 0.000000 | 62.611397 | 0 | 0 | 62.611397 |
| First-feasible Branch I | Success | 0.056924 | 0.057005 | 94.624903 | 70.663856 | 0.000000 | 70.663856 | 0 | 0 | 70.663856 |
| Without prefixes | Success | 0.056961 | 0.071616 | 94.816048 | 62.611397 | 0.000000 | 62.611397 | 0 | 0 | 62.611397 |

### Case #18

[Scene input](benchmark/case_018.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.300504 | 0.430802 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |
| `HA*` | Success | 0.019589 | 0.019662 | 120.100454 | 67.082916 | 29.526587 | 96.609503 | 4 | 1 | 136.609503 |
| `CC-A*` | Success (incumbent) | 1.860227 | 2.111750 | 139.536136 | 146.526504 | 2.500000 | 149.026504 | 1 | 1 | 159.026504 |
| `BIAGT` | Success | 0.011627 | 0.011689 | 120.100454 | 67.082916 | 29.526587 | 96.609503 | 4 | 1 | 136.609503 |
| `RRT*-Connect` | Success | 0.011264 | 1.015631 | 119.777967 | 78.431738 | 48.544311 | 126.976049 | 6 | 2 | 186.976049 |
| `BiRRT-HC` | Success | 0.016355 | 1.031207 | 151.934290 | 126.552301 | 31.522156 | 158.074456 | 6 | 6 | 218.074456 |
| `CC-PRM` | Success | 0.073249 | 0.573738 | 137.382450 | 100.774937 | 7.500000 | 108.274937 | 3 | 3 | 138.274937 |
| `HA*+CG` | Success | 0.019539 | 1.641506 | 120.103472 | 69.726184 | 19.517724 | 89.243908 | 2 | 1 | 109.243908 |
| `HA*+LIOM` | Success | 0.019092 | 3.737045 | 121.703795 | 61.585152 | 11.558551 | 73.143703 | 1 | 1 | 83.143703 |
| `C-MINLP` | Success | 0.612901 | 1.528390 | 130.101322 | 54.566543 | 3.573025 | 58.139569 | 1 | 1 | 68.139569 |
| Uniform I-II-III | Success | 0.455529 | 0.591003 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |
| Branch I only | Branch-I budget | — | 0.253827 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.204905 | 0.442921 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |
| Branch III only | Success | 0.154549 | 0.441797 | 118.153550 | 70.470018 | 2.500000 | 72.970018 | 1 | 1 | 82.970018 |
| Uniform I-III-II | Success | 0.410630 | 0.702740 | 118.153550 | 70.470018 | 2.500000 | 72.970018 | 1 | 1 | 82.970018 |
| Layered Branch I | Success | 0.207777 | 0.346023 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |
| Two entrance classes | Success | 0.212961 | 0.353014 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |
| First-feasible Branch I | Success | 0.306482 | 0.441613 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |
| Without prefixes | Success | 0.306997 | 0.444358 | 129.982409 | 73.855507 | 2.500000 | 76.355507 | 1 | 1 | 86.355507 |

### Case #19

[Scene input](benchmark/case_019.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.069022 | 0.071053 | 114.546650 | 82.336166 | 0.000000 | 82.336166 | 0 | 0 | 82.336166 |
| `HA*` | Success | 0.019723 | 0.019798 | 128.827144 | 77.800354 | 34.711933 | 112.512287 | 6 | 2 | 172.512287 |
| `CC-A*` | Success (incumbent) | 0.028009 | 0.278475 | 115.857144 | 69.076300 | 2.500000 | 71.576300 | 1 | 1 | 81.576300 |
| `BIAGT` | Success | 0.008744 | 0.008795 | 110.240736 | 68.755646 | 20.017724 | 88.773371 | 3 | 0 | 118.773371 |
| `RRT*-Connect` | Success | 0.009437 | 0.727143 | 129.285577 | 95.259830 | 68.062035 | 163.321865 | 9 | 3 | 253.321865 |
| `BiRRT-HC` | Success | 0.008668 | 0.965592 | 144.747752 | 98.135228 | 7.504431 | 105.639659 | 2 | 2 | 125.639659 |
| `CC-PRM` | Success | 0.009767 | 0.510708 | 141.545481 | 102.938185 | 7.500000 | 110.438185 | 3 | 3 | 140.438185 |
| `HA*+CG` | Success | 0.019772 | 1.928185 | 129.045515 | 80.891804 | 21.860398 | 102.752201 | 3 | 2 | 132.752201 |
| `HA*+LIOM` | Success | 0.019947 | 4.013719 | 129.091549 | 69.519597 | 16.820223 | 86.339820 | 2 | 2 | 106.339820 |
| `C-MINLP` | Success | 0.007948 | 2.944527 | 110.168662 | 70.243264 | 20.517724 | 90.760988 | 4 | 0 | 130.760988 |
| Uniform I-II-III | Success | 0.069433 | 0.071517 | 114.546650 | 82.336166 | 0.000000 | 82.336166 | 0 | 0 | 82.336166 |
| Branch I only | Success | 0.116538 | 0.118812 | 114.546650 | 82.336166 | 0.000000 | 82.336166 | 0 | 0 | 82.336166 |
| Branch II only | Search exhausted | — | 2.063177 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.045909 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.074268 | 0.076429 | 114.546650 | 82.336166 | 0.000000 | 82.336166 | 0 | 0 | 82.336166 |
| Layered Branch I | Success | 1.715556 | 1.723045 | 119.607930 | 89.754227 | 5.000000 | 94.754227 | 2 | 2 | 114.754227 |
| Two entrance classes | Success | 1.687526 | 1.695503 | 119.607930 | 89.754227 | 5.000000 | 94.754227 | 2 | 2 | 114.754227 |
| First-feasible Branch I | Success | 0.073892 | 0.074036 | 114.546650 | 82.336166 | 0.000000 | 82.336166 | 0 | 0 | 82.336166 |
| Without prefixes | Success | 0.069431 | 0.071479 | 114.546650 | 82.336166 | 0.000000 | 82.336166 | 0 | 0 | 82.336166 |

### Case #20

[Scene input](benchmark/case_020.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007484 | 0.015673 | 97.199985 | 54.457412 | 0.000000 | 54.457412 | 0 | 0 | 54.457412 |
| `HA*` | Success | 0.011686 | 0.011746 | 97.145317 | 60.512973 | 20.017724 | 80.530697 | 3 | 0 | 110.530697 |
| `CC-A*` | Success | 0.011512 | 0.204566 | 97.218259 | 52.037868 | 0.000000 | 52.037868 | 0 | 0 | 52.037868 |
| `BIAGT` | Success | 0.005485 | 0.005535 | 97.145317 | 60.512973 | 20.017724 | 80.530697 | 3 | 0 | 110.530697 |
| `RRT*-Connect` | Success | 0.005370 | 0.605198 | 97.145317 | 60.512973 | 20.017724 | 80.530697 | 3 | 0 | 110.530697 |
| `BiRRT-HC` | Success | 0.005553 | 0.684991 | 97.165198 | 65.937097 | 0.000000 | 65.937097 | 0 | 0 | 65.937097 |
| `CC-PRM` | Success | 0.005498 | 0.506846 | 97.182671 | 57.096208 | 0.000000 | 57.096208 | 0 | 0 | 57.096208 |
| `HA*+CG` | Success | 0.010355 | 0.641771 | 97.234381 | 64.820131 | 10.008862 | 74.828993 | 1 | 0 | 84.828993 |
| `HA*+LIOM` | Success | 0.010597 | 2.992801 | 97.161440 | 54.401378 | 4.009927 | 58.411305 | 0 | 0 | 58.411305 |
| `C-MINLP` | Success | 0.005341 | 2.587706 | 97.215165 | 52.036212 | 0.000000 | 52.036212 | 0 | 0 | 52.036212 |
| Uniform I-II-III | Success | 0.006371 | 0.014701 | 97.199985 | 54.457412 | 0.000000 | 54.457412 | 0 | 0 | 54.457412 |
| Branch I only | Success | 0.006375 | 0.014929 | 97.199985 | 54.457412 | 0.000000 | 54.457412 | 0 | 0 | 54.457412 |
| Branch II only | Search exhausted | — | 2.401140 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.034730 | 0.157652 | 113.038546 | 67.749212 | 2.500000 | 70.249212 | 1 | 1 | 80.249212 |
| Uniform I-III-II | Success | 0.006427 | 0.014723 | 97.199985 | 54.457412 | 0.000000 | 54.457412 | 0 | 0 | 54.457412 |
| Layered Branch I | Success | 0.006464 | 0.006516 | 97.181461 | 59.685801 | 0.000000 | 59.685801 | 0 | 0 | 59.685801 |
| Two entrance classes | Success | 0.006383 | 0.014604 | 97.199985 | 54.457412 | 0.000000 | 54.457412 | 0 | 0 | 54.457412 |
| First-feasible Branch I | Success | 0.006484 | 0.006540 | 97.181461 | 59.685801 | 0.000000 | 59.685801 | 0 | 0 | 59.685801 |
| Without prefixes | Success | 0.006326 | 0.014810 | 97.199985 | 54.457412 | 0.000000 | 54.457412 | 0 | 0 | 54.457412 |

### Case #21

[Scene input](benchmark/case_021.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005696 | 0.012224 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |
| `HA*` | Success | 0.013798 | 0.013864 | 45.420869 | 35.983042 | 20.017724 | 56.000767 | 3 | 0 | 86.000767 |
| `CC-A*` | Success (incumbent) | 0.014458 | 0.264935 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |
| `BIAGT` | Success | 0.005157 | 0.005206 | 45.420869 | 35.983042 | 20.017724 | 56.000767 | 3 | 0 | 86.000767 |
| `RRT*-Connect` | Success | 0.005643 | 1.019748 | 45.420869 | 35.983042 | 20.017724 | 56.000767 | 3 | 0 | 86.000767 |
| `BiRRT-HC` | Success | 0.005765 | 1.013956 | 45.539997 | 45.178320 | 0.000000 | 45.178320 | 0 | 0 | 45.178320 |
| `CC-PRM` | Success | 0.006748 | 0.508239 | 45.666985 | 37.763878 | 0.000000 | 37.763878 | 0 | 0 | 37.763878 |
| `HA*+CG` | Success | 0.013464 | 0.294536 | 45.426008 | 36.494931 | 10.008862 | 46.503793 | 1 | 0 | 56.503793 |
| `HA*+LIOM` | Success | 0.014893 | 1.418686 | 45.492734 | 28.569396 | 4.647818 | 33.217214 | 0 | 0 | 33.217214 |
| `C-MINLP` | Success | 0.004878 | 0.317907 | 45.941283 | 26.399271 | 0.544450 | 26.943721 | 0 | 0 | 26.943721 |
| Uniform I-II-III | Success | 0.005796 | 0.012362 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |
| Branch I only | Success | 0.006163 | 0.015121 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |
| Branch II only | Search exhausted | — | 5.902105 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.017101 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.006548 | 0.013232 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |
| Layered Branch I | Success | 0.005831 | 0.005883 | 45.666962 | 37.767574 | 0.000000 | 37.767574 | 0 | 0 | 37.767574 |
| Two entrance classes | Success | 0.005978 | 0.012869 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |
| First-feasible Branch I | Success | 0.005881 | 0.005933 | 45.666962 | 37.767574 | 0.000000 | 37.767574 | 0 | 0 | 37.767574 |
| Without prefixes | Success | 0.005895 | 0.012542 | 45.968527 | 28.246335 | 0.000000 | 28.246335 | 0 | 0 | 28.246335 |

### Case #22

[Scene input](benchmark/case_022.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.134200 | 0.135132 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |
| `HA*` | Success | 0.014363 | 0.014431 | 47.850897 | 37.640253 | 20.017724 | 57.657978 | 3 | 0 | 87.657978 |
| `CC-A*` | Success (incumbent) | 0.019919 | 0.270474 | 48.368605 | 49.475643 | 0.000000 | 49.475643 | 0 | 0 | 49.475643 |
| `BIAGT` | Success | 0.005106 | 0.005154 | 47.850897 | 37.640253 | 20.017724 | 57.657978 | 3 | 0 | 87.657978 |
| `RRT*-Connect` | Success | 0.007231 | 1.011100 | 47.850897 | 37.640253 | 20.017724 | 57.657978 | 3 | 0 | 87.657978 |
| `BiRRT-HC` | Success | 0.007058 | 1.020380 | 48.329996 | 47.485098 | 0.000000 | 47.485098 | 0 | 0 | 47.485098 |
| `CC-PRM` | Success | 0.006973 | 0.507407 | 60.741031 | 55.277018 | 5.000000 | 60.277018 | 2 | 2 | 80.277018 |
| `HA*+CG` | Success | 0.013563 | 0.496011 | 47.852861 | 37.834507 | 10.008862 | 47.843369 | 1 | 0 | 57.843369 |
| `HA*+LIOM` | Success | 0.015208 | 1.643018 | 48.309076 | 31.943832 | 4.236818 | 36.180650 | 0 | 0 | 36.180650 |
| `C-MINLP` | Success | 0.005874 | 0.482062 | 48.193752 | 30.638217 | 4.875860 | 35.514077 | 0 | 0 | 35.514077 |
| Uniform I-II-III | Success | 0.133975 | 0.134930 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |
| Branch I only | Success | 0.156581 | 0.157537 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |
| Branch II only | Search exhausted | — | 5.534670 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.012510 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.136789 | 0.137714 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |
| Layered Branch I | Success | 5.710857 | 5.829478 | 170.035380 | 99.648093 | 5.000000 | 104.648093 | 2 | 2 | 124.648093 |
| Two entrance classes | Success | 0.137405 | 0.138333 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |
| First-feasible Branch I | Success | 0.136184 | 0.136336 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |
| Without prefixes | Success | 0.134644 | 0.135562 | 144.161036 | 97.757951 | 0.000000 | 97.757951 | 0 | 0 | 97.757951 |

### Case #23

[Scene input](benchmark/case_023.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005837 | 0.012326 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |
| `HA*` | Success | 0.014864 | 0.014938 | 45.693175 | 36.051137 | 20.017724 | 56.068862 | 3 | 0 | 86.068862 |
| `CC-A*` | Success (incumbent) | 0.014320 | 0.264704 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |
| `BIAGT` | Success | 0.007609 | 0.007675 | 45.693175 | 36.051137 | 20.017724 | 56.068862 | 3 | 0 | 86.068862 |
| `RRT*-Connect` | Success | 0.005054 | 1.010548 | 45.693175 | 36.051137 | 20.017724 | 56.068862 | 3 | 0 | 86.068862 |
| `BiRRT-HC` | Success | 0.006295 | 1.006965 | 45.802497 | 45.149872 | 0.000000 | 45.149872 | 0 | 0 | 45.149872 |
| `CC-PRM` | Success | 0.005456 | 0.507302 | 45.917842 | 37.668008 | 0.000000 | 37.668008 | 0 | 0 | 37.668008 |
| `HA*+CG` | Success | 0.014327 | 0.303423 | 45.697820 | 37.007049 | 10.008862 | 47.015911 | 1 | 0 | 57.015911 |
| `HA*+LIOM` | Success | 0.013493 | 1.625692 | 45.741802 | 29.639261 | 4.853286 | 34.492547 | 0 | 0 | 34.492547 |
| `C-MINLP` | Success | 0.005678 | 0.417927 | 46.167502 | 26.512380 | 0.000000 | 26.512380 | 0 | 0 | 26.512380 |
| Uniform I-II-III | Success | 0.005751 | 0.012489 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |
| Branch I only | Success | 0.006204 | 0.012712 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |
| Branch II only | Search exhausted | — | 5.715925 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.013322 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.005840 | 0.012417 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |
| Layered Branch I | Success | 0.005856 | 0.005912 | 45.917686 | 37.698050 | 0.000000 | 37.698050 | 0 | 0 | 37.698050 |
| Two entrance classes | Success | 0.005792 | 0.012385 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |
| First-feasible Branch I | Success | 0.005801 | 0.005856 | 45.917686 | 37.698050 | 0.000000 | 37.698050 | 0 | 0 | 37.698050 |
| Without prefixes | Success | 0.005833 | 0.012383 | 46.184417 | 28.330513 | 0.000000 | 28.330513 | 0 | 0 | 28.330513 |

### Case #24

[Scene input](benchmark/case_024.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.549996 | 0.811571 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |
| `HA*` | Success | 0.024310 | 0.024393 | 92.960528 | 57.285399 | 29.526587 | 86.811986 | 4 | 1 | 126.811986 |
| `CC-A*` | Success (incumbent) | 0.080246 | 0.330526 | 83.623559 | 53.068880 | 2.500000 | 55.568880 | 1 | 1 | 65.568880 |
| `BIAGT` | Success | 0.009262 | 0.009315 | 75.724689 | 54.584263 | 29.526587 | 84.110850 | 4 | 1 | 124.110850 |
| `RRT*-Connect` | Success | 0.010644 | 1.032937 | 75.724689 | 54.584263 | 29.526587 | 84.110850 | 4 | 1 | 124.110850 |
| `BiRRT-HC` | Success | 0.016161 | 1.024867 | 77.268633 | 79.715848 | 9.508862 | 89.224710 | 1 | 1 | 99.224710 |
| `CC-PRM` | Success | 0.026935 | 0.529121 | 106.935203 | 87.816378 | 5.000000 | 92.816378 | 2 | 2 | 112.816378 |
| `HA*+CG` | Success | 0.024787 | 1.089112 | 92.962695 | 58.319634 | 19.517724 | 77.837359 | 2 | 1 | 97.837359 |
| `HA*+LIOM` | Success | 0.024080 | 3.449886 | 94.925882 | 52.578749 | 11.854855 | 64.433604 | 1 | 1 | 74.433604 |
| `C-MINLP` | Success | 0.714297 | 4.371564 | 127.726501 | 83.043881 | 25.703071 | 108.746952 | 5 | 2 | 158.746952 |
| Uniform I-II-III | Success | 0.584478 | 0.859162 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |
| Branch I only | Search exhausted | — | 0.162793 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.494444 | 0.762995 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |
| Branch III only | Success | 0.172992 | 0.562011 | 88.613292 | 56.310395 | 2.500000 | 58.810395 | 1 | 1 | 68.810395 |
| Uniform I-III-II | Success | 0.284946 | 0.524921 | 88.613292 | 56.310395 | 2.500000 | 58.810395 | 1 | 1 | 68.810395 |
| Layered Branch I | Success | 0.472334 | 0.742678 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |
| Two entrance classes | Success | 0.472467 | 0.742864 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |
| First-feasible Branch I | Success | 0.570859 | 0.849355 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |
| Without prefixes | Success | 0.549427 | 0.811328 | 101.811066 | 63.612572 | 2.500000 | 66.112572 | 1 | 1 | 76.112572 |

### Case #25

[Scene input](benchmark/case_025.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006790 | 0.011784 | 98.246799 | 55.143133 | 0.000000 | 55.143133 | 0 | 0 | 55.143133 |
| `HA*` | Success | 0.007460 | 0.007513 | 98.205578 | 61.268734 | 20.017724 | 81.286458 | 3 | 0 | 111.286458 |
| `CC-A*` | Success | 0.008387 | 0.133531 | 98.260019 | 52.558732 | 0.000000 | 52.558732 | 0 | 0 | 52.558732 |
| `BIAGT` | Success | 0.004870 | 0.004914 | 98.205578 | 61.268734 | 20.017724 | 81.286458 | 3 | 0 | 111.286458 |
| `RRT*-Connect` | Success | 0.003466 | 0.471552 | 98.205578 | 61.268734 | 20.017724 | 81.286458 | 3 | 0 | 111.286458 |
| `BiRRT-HC` | Success | 0.004403 | 0.558529 | 98.221685 | 67.908663 | 0.000000 | 67.908663 | 0 | 0 | 67.908663 |
| `CC-PRM` | Success | 0.003577 | 0.504295 | 98.235890 | 58.799420 | 0.000000 | 58.799420 | 0 | 0 | 58.799420 |
| `HA*+CG` | Success | 0.008542 | 0.875076 | 98.206498 | 65.364930 | 10.008862 | 75.373792 | 1 | 0 | 85.373792 |
| `HA*+LIOM` | Success | 0.007486 | 2.799977 | 98.223342 | 54.887940 | 3.848053 | 58.735992 | 0 | 0 | 58.735992 |
| `C-MINLP` | Success | 0.003449 | 2.517286 | 98.258744 | 52.558001 | 0.500000 | 53.058001 | 0 | 0 | 53.058001 |
| Uniform I-II-III | Success | 0.004203 | 0.009402 | 98.246799 | 55.143133 | 0.000000 | 55.143133 | 0 | 0 | 55.143133 |
| Branch I only | Success | 0.004517 | 0.009595 | 98.246799 | 55.143133 | 0.000000 | 55.143133 | 0 | 0 | 55.143133 |
| Branch II only | Success | 0.122698 | 0.266073 | 179.202618 | 87.925749 | 2.500000 | 90.425749 | 1 | 1 | 100.425749 |
| Branch III only | Success | 0.078957 | 0.190239 | 114.138503 | 68.406892 | 2.500000 | 70.906892 | 1 | 1 | 80.906892 |
| Uniform I-III-II | Success | 0.004356 | 0.009534 | 98.246799 | 55.143133 | 0.000000 | 55.143133 | 0 | 0 | 55.143133 |
| Layered Branch I | Success | 0.004302 | 0.004340 | 98.233855 | 60.509441 | 0.000000 | 60.509441 | 0 | 0 | 60.509441 |
| Two entrance classes | Success | 0.004171 | 0.009186 | 98.246799 | 55.143133 | 0.000000 | 55.143133 | 0 | 0 | 55.143133 |
| First-feasible Branch I | Success | 0.004189 | 0.004224 | 98.233855 | 60.509441 | 0.000000 | 60.509441 | 0 | 0 | 60.509441 |
| Without prefixes | Success | 0.004339 | 0.009571 | 98.246799 | 55.143133 | 0.000000 | 55.143133 | 0 | 0 | 55.143133 |

### Case #26

[Scene input](benchmark/case_026.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.286229 | 0.348498 | 137.584927 | 76.286350 | 2.500000 | 78.786350 | 1 | 1 | 88.786350 |
| `HA*` | Success | 0.020116 | 0.020182 | 127.778692 | 68.515667 | 29.526587 | 98.042254 | 4 | 1 | 138.042254 |
| `CC-A*` | Success (incumbent) | 9.027722 | 9.284882 | 141.641579 | 148.388388 | 2.500000 | 150.888388 | 1 | 1 | 160.888388 |
| `BIAGT` | Success | 0.011837 | 0.011901 | 127.778692 | 68.515667 | 29.526587 | 98.042254 | 4 | 1 | 138.042254 |
| `RRT*-Connect` | Success | 0.012036 | 1.024173 | 132.071218 | 76.094027 | 48.544311 | 124.638338 | 6 | 2 | 184.638338 |
| `BiRRT-HC` | Success | 0.015098 | 1.018431 | 133.305940 | 94.362917 | 21.517724 | 115.880641 | 3 | 3 | 145.880641 |
| `CC-PRM` | Success | 0.035315 | 0.536845 | 127.019178 | 94.527165 | 2.500000 | 97.027165 | 1 | 1 | 107.027165 |
| `HA*+CG` | Success | 0.019990 | 1.722685 | 127.781059 | 70.194216 | 19.517724 | 89.711940 | 2 | 1 | 109.711940 |
| `HA*+LIOM` | Success | 0.019259 | 4.138768 | 129.279812 | 63.367927 | 11.523398 | 74.891325 | 1 | 1 | 84.891325 |
| `C-MINLP` | Success | 1.676403 | 5.338787 | 130.710591 | 72.660790 | 30.026587 | 102.687377 | 5 | 1 | 152.687377 |
| Uniform I-II-III | Success | 0.138527 | 0.155620 | 207.067721 | 124.726879 | 0.000000 | 124.726879 | 0 | 0 | 124.726879 |
| Branch I only | Success | 0.135001 | 0.151673 | 207.067721 | 124.726879 | 0.000000 | 124.726879 | 0 | 0 | 124.726879 |
| Branch II only | Success | 0.319193 | 0.441601 | 137.584927 | 76.286350 | 2.500000 | 78.786350 | 1 | 1 | 88.786350 |
| Branch III only | Success | 0.157468 | 0.442849 | 130.836020 | 76.062662 | 2.500000 | 78.562662 | 1 | 1 | 88.562662 |
| Uniform I-III-II | Success | 0.134491 | 0.150940 | 207.067721 | 124.726879 | 0.000000 | 124.726879 | 0 | 0 | 124.726879 |
| Layered Branch I | Success | 0.184107 | 0.246915 | 137.584927 | 76.286350 | 2.500000 | 78.786350 | 1 | 1 | 88.786350 |
| Two entrance classes | Success | 0.191525 | 0.255103 | 137.584927 | 76.286350 | 2.500000 | 78.786350 | 1 | 1 | 88.786350 |
| First-feasible Branch I | Success | 0.292683 | 0.361648 | 137.584927 | 76.286350 | 2.500000 | 78.786350 | 1 | 1 | 88.786350 |
| Without prefixes | Success | 0.296180 | 0.360803 | 137.584927 | 76.286350 | 2.500000 | 78.786350 | 1 | 1 | 88.786350 |

### Case #27

[Scene input](benchmark/case_027.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 2.938312 | 2.940801 | 146.144344 | 89.008907 | 0.000000 | 89.008907 | 0 | 0 | 89.008907 |
| `HA*` | Success | 0.009803 | 0.009859 | 82.701186 | 54.414224 | 29.526587 | 83.940811 | 4 | 1 | 123.940811 |
| `CC-A*` | Timeout | — | 9.812040 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.007894 | 0.007973 | 82.701186 | 54.414224 | 29.526587 | 83.940811 | 4 | 1 | 123.940811 |
| `RRT*-Connect` | Success | 0.007270 | 0.730050 | 122.364561 | 92.284641 | 59.053173 | 151.337814 | 9 | 3 | 241.337814 |
| `BiRRT-HC` | Success | 0.014737 | 1.023839 | 255.238853 | 166.242997 | 12.008862 | 178.251859 | 2 | 2 | 198.251859 |
| `CC-PRM` | Success | 0.090152 | 0.591028 | 116.778873 | 88.583875 | 10.000000 | 98.583875 | 4 | 4 | 138.583875 |
| `HA*+CG` | Success | 0.009754 | 0.331504 | 82.701362 | 61.141005 | 19.517724 | 80.658729 | 2 | 1 | 100.658729 |
| `HA*+LIOM` | Success | 0.009764 | 2.305165 | 82.701186 | 54.414224 | 29.526587 | 83.940811 | 4 | 1 | 123.940811 |
| `C-MINLP` | Success | 2.727696 | 4.232244 | 88.002687 | 64.534330 | 35.711933 | 100.246263 | 7 | 1 | 170.246263 |
| Uniform I-II-III | Success | 4.517689 | 4.521936 | 146.144344 | 89.008907 | 0.000000 | 89.008907 | 0 | 0 | 89.008907 |
| Branch I only | Branch-I budget | — | 0.253076 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 2.287087 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 1.213098 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 4.511519 | 4.515440 | 146.144344 | 89.008907 | 0.000000 | 89.008907 | 0 | 0 | 89.008907 |
| Layered Branch I | Success | 3.218967 | 3.226308 | 146.144344 | 89.008907 | 0.000000 | 89.008907 | 0 | 0 | 89.008907 |
| Two entrance classes | Success | 3.113802 | 3.121211 | 146.144344 | 89.008907 | 0.000000 | 89.008907 | 0 | 0 | 89.008907 |
| First-feasible Branch I | Success | 3.203339 | 3.207118 | 146.144344 | 89.008907 | 0.000000 | 89.008907 | 0 | 0 | 89.008907 |
| Without prefixes | Search exhausted | — | 2.704704 | — | — | — | — | — | — | — |

### Case #28

[Scene input](benchmark/case_028.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.009078 | 0.017389 | 115.632692 | 64.209858 | 0.000000 | 64.209858 | 0 | 0 | 64.209858 |
| `HA*` | Success | 0.012261 | 0.012345 | 115.569183 | 70.366060 | 20.017724 | 90.383784 | 3 | 0 | 120.383784 |
| `CC-A*` | Success | 0.012901 | 0.206862 | 115.655089 | 61.256280 | 0.000000 | 61.256280 | 0 | 0 | 61.256280 |
| `BIAGT` | Success | 0.005744 | 0.005806 | 115.569183 | 70.366060 | 20.017724 | 90.383784 | 3 | 0 | 120.383784 |
| `RRT*-Connect` | Success | 0.005707 | 0.716187 | 115.569183 | 70.366060 | 20.017724 | 90.383784 | 3 | 0 | 120.383784 |
| `BiRRT-HC` | Success | 0.005866 | 0.760650 | 115.592494 | 78.273139 | 0.000000 | 78.273139 | 0 | 0 | 78.273139 |
| `CC-PRM` | Success | 0.005945 | 0.507039 | 115.613463 | 69.529442 | 0.000000 | 69.529442 | 0 | 0 | 69.529442 |
| `HA*+CG` | Success | 0.012160 | 1.235565 | 115.587006 | 73.257647 | 10.008862 | 83.266509 | 1 | 0 | 93.266509 |
| `HA*+LIOM` | Success | 0.012256 | 3.314213 | 115.633598 | 67.572435 | 3.625793 | 71.198228 | 0 | 0 | 71.198228 |
| `C-MINLP` | Success | 0.005678 | 2.932809 | 115.569183 | 70.366060 | 20.017724 | 90.383784 | 3 | 0 | 120.383784 |
| Uniform I-II-III | Success | 0.006783 | 0.015073 | 115.632692 | 64.209858 | 0.000000 | 64.209858 | 0 | 0 | 64.209858 |
| Branch I only | Success | 0.007305 | 0.015734 | 115.632692 | 64.209858 | 0.000000 | 64.209858 | 0 | 0 | 64.209858 |
| Branch II only | Search exhausted | — | 3.236444 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.048319 | 0.162607 | 131.519354 | 77.478896 | 2.500000 | 79.978896 | 1 | 1 | 89.978896 |
| Uniform I-III-II | Success | 0.006806 | 0.015189 | 115.632692 | 64.209858 | 0.000000 | 64.209858 | 0 | 0 | 64.209858 |
| Layered Branch I | Success | 0.007063 | 0.007126 | 115.611633 | 70.153841 | 0.000000 | 70.153841 | 0 | 0 | 70.153841 |
| Two entrance classes | Success | 0.006531 | 0.014915 | 115.632692 | 64.209858 | 0.000000 | 64.209858 | 0 | 0 | 64.209858 |
| First-feasible Branch I | Success | 0.006770 | 0.006835 | 115.611633 | 70.153841 | 0.000000 | 70.153841 | 0 | 0 | 70.153841 |
| Without prefixes | Success | 0.006886 | 0.015231 | 115.632692 | 64.209858 | 0.000000 | 64.209858 | 0 | 0 | 64.209858 |

### Case #29

[Scene input](benchmark/case_029.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006179 | 0.013260 | 102.106066 | 56.455442 | 0.000000 | 56.455442 | 0 | 0 | 56.455442 |
| `HA*` | Success | 0.012754 | 0.012829 | 102.025190 | 62.346170 | 20.017724 | 82.363895 | 3 | 0 | 112.363895 |
| `CC-A*` | Success | 0.013646 | 0.187716 | 102.132883 | 54.495167 | 0.000000 | 54.495167 | 0 | 0 | 54.495167 |
| `BIAGT` | Success | 0.005078 | 0.005135 | 102.025190 | 62.346170 | 20.017724 | 82.363895 | 3 | 0 | 112.363895 |
| `RRT*-Connect` | Success | 0.005032 | 0.570214 | 102.025190 | 62.346170 | 20.017724 | 82.363895 | 3 | 0 | 112.363895 |
| `BiRRT-HC` | Success | 0.005581 | 0.798807 | 102.052308 | 65.509513 | 0.000000 | 65.509513 | 0 | 0 | 65.509513 |
| `CC-PRM` | Success | 0.005119 | 0.505722 | 102.076331 | 60.490114 | 0.000000 | 60.490114 | 0 | 0 | 60.490114 |
| `HA*+CG` | Success | 0.010579 | 0.425074 | 102.117104 | 62.703478 | 10.008862 | 72.712340 | 1 | 0 | 82.712340 |
| `HA*+LIOM` | Success | 0.010509 | 2.940392 | 102.167438 | 56.279649 | 0.787452 | 57.067101 | 0 | 0 | 57.067101 |
| `C-MINLP` | Success | 0.005060 | 2.427663 | 102.125837 | 54.491548 | 0.000000 | 54.491548 | 0 | 0 | 54.491548 |
| Uniform I-II-III | Success | 0.006074 | 0.013543 | 102.106066 | 56.455442 | 0.000000 | 56.455442 | 0 | 0 | 56.455442 |
| Branch I only | Success | 0.005885 | 0.013049 | 102.106066 | 56.455442 | 0.000000 | 56.455442 | 0 | 0 | 56.455442 |
| Branch II only | Search exhausted | — | 3.228742 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.051710 | 0.154822 | 118.092789 | 69.531928 | 2.500000 | 72.031928 | 1 | 1 | 82.031928 |
| Uniform I-III-II | Success | 0.005838 | 0.013078 | 102.106066 | 56.455442 | 0.000000 | 56.455442 | 0 | 0 | 56.455442 |
| Layered Branch I | Success | 0.005855 | 0.005912 | 102.076161 | 61.298129 | 0.000000 | 61.298129 | 0 | 0 | 61.298129 |
| Two entrance classes | Success | 0.006072 | 0.013159 | 102.106066 | 56.455442 | 0.000000 | 56.455442 | 0 | 0 | 56.455442 |
| First-feasible Branch I | Success | 0.006133 | 0.006193 | 102.076161 | 61.298129 | 0.000000 | 61.298129 | 0 | 0 | 61.298129 |
| Without prefixes | Success | 0.006028 | 0.013228 | 102.106066 | 56.455442 | 0.000000 | 56.455442 | 0 | 0 | 56.455442 |

### Case #30

[Scene input](benchmark/case_030.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 6.361765 | 6.589342 | 215.686284 | 110.529071 | 5.000000 | 115.529071 | 2 | 2 | 135.529071 |
| `HA*` | Success | 0.011903 | 0.011981 | 106.497193 | 59.347182 | 29.526587 | 88.873769 | 4 | 2 | 128.873769 |
| `CC-A*` | Success (incumbent) | 4.822196 | 5.079439 | 112.140504 | 81.951720 | 5.000000 | 86.951720 | 2 | 2 | 106.951720 |
| `BIAGT` | Success | 0.006761 | 0.006817 | 106.497193 | 59.347182 | 29.526587 | 88.873769 | 4 | 2 | 128.873769 |
| `RRT*-Connect` | Success | 0.005672 | 0.683081 | 106.497193 | 59.347182 | 29.526587 | 88.873769 | 4 | 2 | 128.873769 |
| `BiRRT-HC` | Success | 0.005837 | 1.008086 | 106.603120 | 70.897913 | 12.008862 | 82.906775 | 2 | 2 | 102.906775 |
| `CC-PRM` | Success | 0.014645 | 0.515046 | 213.282898 | 124.091406 | 0.000000 | 124.091406 | 0 | 0 | 124.091406 |
| `HA*+CG` | Success | 0.011760 | 1.201479 | 106.526996 | 65.868056 | 19.517724 | 85.385780 | 2 | 2 | 105.385780 |
| `HA*+LIOM` | Success | 0.011793 | 3.104223 | 106.933732 | 52.463070 | 18.896023 | 71.359094 | 2 | 2 | 91.359094 |
| `C-MINLP` | Success | 1.492382 | 4.115702 | 112.547869 | 56.636341 | 5.000000 | 61.636341 | 2 | 2 | 81.636341 |
| Uniform I-II-III | Timeout | — | 9.806927 | — | — | — | — | — | — | — |
| Branch I only | Branch-I budget | — | 0.253625 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 2.259245 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 1.700067 | — | — | — | — | — | — | — |
| Uniform I-III-II | Timeout | — | 9.817558 | — | — | — | — | — | — | — |
| Layered Branch I | Success | 8.526433 | 8.826060 | 215.686284 | 110.529071 | 5.000000 | 115.529071 | 2 | 2 | 135.529071 |
| Two entrance classes | Success | 8.304268 | 8.819346 | 215.686284 | 110.529071 | 5.000000 | 115.529071 | 2 | 2 | 135.529071 |
| First-feasible Branch I | Success | 8.899509 | 9.198390 | 215.686284 | 110.529071 | 5.000000 | 115.529071 | 2 | 2 | 135.529071 |
| Without prefixes | Search exhausted | — | 3.667255 | — | — | — | — | — | — | — |

### Case #31

[Scene input](benchmark/case_031.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.008529 | 0.009551 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| `HA*` | Success | 0.013057 | 0.013134 | 131.022758 | 69.169356 | 29.526587 | 98.695943 | 4 | 1 | 138.695943 |
| `CC-A*` | Success (incumbent) | 0.013528 | 0.263900 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| `BIAGT` | Success | 0.006571 | 0.006623 | 131.022758 | 69.169356 | 29.526587 | 98.695943 | 4 | 1 | 138.695943 |
| `RRT*-Connect` | Success | 0.006569 | 0.607196 | 118.305346 | 76.008183 | 29.526587 | 105.534770 | 4 | 1 | 145.534770 |
| `BiRRT-HC` | Success | 0.006112 | 0.893931 | 119.072180 | 85.506993 | 9.508862 | 95.015855 | 1 | 1 | 105.015855 |
| `CC-PRM` | Success | 0.006992 | 0.509273 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| `HA*+CG` | Success | 0.012984 | 0.909103 | 131.025147 | 71.020830 | 19.517724 | 90.538555 | 2 | 1 | 110.538555 |
| `HA*+LIOM` | Success | 0.013991 | 3.373457 | 131.947862 | 62.870443 | 13.135539 | 76.005982 | 1 | 1 | 86.005982 |
| `C-MINLP` | Success | 0.006146 | 2.900559 | 123.704754 | 66.337535 | 1.355144 | 67.692678 | 0 | 0 | 67.692678 |
| Uniform I-II-III | Success | 0.007271 | 0.008309 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| Branch I only | Success | 0.007189 | 0.008297 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| Branch II only | Success | 0.132828 | 0.285786 | 145.824538 | 72.701650 | 2.500000 | 75.201650 | 1 | 1 | 85.201650 |
| Branch III only | Success | 0.201109 | 0.422447 | 134.590941 | 78.420656 | 2.500000 | 80.920656 | 1 | 1 | 90.920656 |
| Uniform I-III-II | Success | 0.007383 | 0.008429 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| Layered Branch I | Success | 0.007310 | 0.007377 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| Two entrance classes | Success | 0.007385 | 0.008403 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| First-feasible Branch I | Success | 0.007385 | 0.007455 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |
| Without prefixes | Success | 0.007470 | 0.008545 | 122.986249 | 77.308992 | 0.000000 | 77.308992 | 0 | 0 | 77.308992 |

### Case #32

[Scene input](benchmark/case_032.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.079689 | 0.160267 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| `HA*` | Success | 0.013906 | 0.013967 | 110.610622 | 74.307732 | 25.203071 | 99.510802 | 5 | 1 | 149.510802 |
| `CC-A*` | Success (incumbent) | 0.069261 | 0.319921 | 109.606373 | 95.764788 | 2.500000 | 98.264788 | 1 | 1 | 108.264788 |
| `BIAGT` | Success | 0.007900 | 0.007946 | 105.349408 | 68.784575 | 29.526587 | 98.311161 | 4 | 1 | 138.311161 |
| `RRT*-Connect` | Success | 0.005770 | 0.480242 | 139.600443 | 89.616514 | 51.044311 | 140.660825 | 7 | 3 | 210.660825 |
| `BiRRT-HC` | Success | 0.010713 | 0.531231 | 178.912860 | 149.040714 | 45.535449 | 194.576163 | 7 | 7 | 264.576163 |
| `CC-PRM` | Success | 0.037503 | 0.538030 | 135.383474 | 113.623364 | 7.500000 | 121.123364 | 3 | 3 | 151.123364 |
| `HA*+CG` | Success | 0.015352 | 1.817482 | 110.633111 | 74.182975 | 12.351535 | 86.534510 | 2 | 1 | 106.534510 |
| `HA*+LIOM` | Success | 0.010738 | 3.386058 | 110.670285 | 66.262184 | 7.734205 | 73.996390 | 1 | 1 | 83.996390 |
| `C-MINLP` | Success | 5.655065 | 6.849002 | 142.029502 | 62.578796 | 2.500000 | 65.078796 | 1 | 1 | 75.078796 |
| Uniform I-II-III | Success | 0.081103 | 0.165999 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Branch I only | Search exhausted | — | 0.004188 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 0.753502 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.037653 | 0.117885 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Uniform I-III-II | Success | 0.043076 | 0.124001 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Layered Branch I | Success | 0.081801 | 0.166704 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Two entrance classes | Success | 0.079150 | 0.162388 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| First-feasible Branch I | Success | 0.082617 | 0.170112 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Without prefixes | Success | 0.078402 | 0.159041 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |

### Case #33

[Scene input](benchmark/case_033.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.111363 | 0.239349 | 141.522577 | 71.488940 | 2.500000 | 73.988940 | 1 | 1 | 83.988940 |
| `HA*` | Success | 0.087228 | 0.087453 | 133.777378 | 82.326748 | 34.711933 | 117.038681 | 6 | 1 | 177.038681 |
| `CC-A*` | Success (incumbent) | 2.051088 | 2.304368 | 165.894264 | 116.502311 | 2.500000 | 119.002311 | 1 | 1 | 129.002311 |
| `BIAGT` | Success | 0.010660 | 0.010736 | 131.743252 | 82.983989 | 29.526587 | 112.510576 | 5 | 1 | 162.510576 |
| `RRT*-Connect` | Success | 0.006975 | 0.773718 | 137.814661 | 89.729928 | 48.544311 | 138.274239 | 6 | 3 | 198.274239 |
| `BiRRT-HC` | Success | 0.010858 | 0.898742 | 212.859100 | 136.259920 | 14.513293 | 150.773213 | 2 | 2 | 170.773213 |
| `CC-PRM` | Success | 0.323843 | 0.824706 | 167.040228 | 117.029751 | 7.500000 | 124.529751 | 3 | 3 | 154.529751 |
| `HA*+CG` | Success | 0.088379 | 0.770413 | 133.696289 | 85.337038 | 14.513293 | 99.850331 | 2 | 1 | 119.850331 |
| `HA*+LIOM` | Success | 0.087693 | 3.920852 | 134.136454 | 73.898004 | 9.735613 | 83.633617 | 1 | 1 | 93.633617 |
| `C-MINLP` | Success | 0.191770 | 3.507757 | 131.807964 | 71.267874 | 30.026587 | 101.294461 | 5 | 1 | 151.294461 |
| Uniform I-II-III | Success | 0.118074 | 0.125675 | 201.701796 | 116.097689 | 0.000000 | 116.097689 | 0 | 0 | 116.097689 |
| Branch I only | Success | 0.119284 | 0.126851 | 201.701796 | 116.097689 | 0.000000 | 116.097689 | 0 | 0 | 116.097689 |
| Branch II only | Success | 0.109812 | 0.238904 | 141.522577 | 71.488940 | 2.500000 | 73.988940 | 1 | 1 | 83.988940 |
| Branch III only | Success | 0.104036 | 0.282511 | 147.258887 | 80.633854 | 2.500000 | 83.133854 | 1 | 1 | 93.133854 |
| Uniform I-III-II | Success | 0.123980 | 0.131488 | 201.701796 | 116.097689 | 0.000000 | 116.097689 | 0 | 0 | 116.097689 |
| Layered Branch I | Success | 0.120453 | 0.257085 | 141.522577 | 71.488940 | 2.500000 | 73.988940 | 1 | 1 | 83.988940 |
| Two entrance classes | Success | 0.115115 | 0.248786 | 141.522577 | 71.488940 | 2.500000 | 73.988940 | 1 | 1 | 83.988940 |
| First-feasible Branch I | Success | 0.115493 | 0.252042 | 141.522577 | 71.488940 | 2.500000 | 73.988940 | 1 | 1 | 83.988940 |
| Without prefixes | Success | 0.120012 | 0.265448 | 141.522577 | 71.488940 | 2.500000 | 73.988940 | 1 | 1 | 83.988940 |

### Case #34

[Scene input](benchmark/case_034.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007274 | 0.016817 | 50.645549 | 30.515735 | 0.000000 | 30.515735 | 0 | 0 | 30.515735 |
| `HA*` | Success | 0.018247 | 0.018314 | 50.204023 | 38.278198 | 20.017724 | 58.295923 | 3 | 0 | 88.295923 |
| `CC-A*` | Success (incumbent) | 0.018735 | 0.269078 | 50.818563 | 28.837944 | 0.000000 | 28.837944 | 0 | 0 | 28.837944 |
| `BIAGT` | Success | 0.006924 | 0.006975 | 50.204023 | 38.278198 | 20.017724 | 58.295923 | 3 | 0 | 88.295923 |
| `RRT*-Connect` | Success | 0.006477 | 1.025240 | 50.204023 | 38.278198 | 20.017724 | 58.295923 | 3 | 0 | 88.295923 |
| `BiRRT-HC` | Success | 0.006579 | 1.007506 | 50.308604 | 47.286436 | 0.000000 | 47.286436 | 0 | 0 | 47.286436 |
| `CC-PRM` | Success | 0.006996 | 0.507273 | 50.415681 | 39.671947 | 0.000000 | 39.671947 | 0 | 0 | 39.671947 |
| `HA*+CG` | Success | 0.017646 | 0.710555 | 50.216161 | 39.986437 | 10.008862 | 49.995299 | 1 | 0 | 59.995299 |
| `HA*+LIOM` | Success | 0.017911 | 1.867250 | 50.255118 | 31.685155 | 4.775489 | 36.460643 | 0 | 0 | 36.460643 |
| `C-MINLP` | Success | 0.006777 | 0.387492 | 50.741662 | 28.799460 | 0.000000 | 28.799460 | 0 | 0 | 28.799460 |
| Uniform I-II-III | Success | 0.007403 | 0.016880 | 50.645549 | 30.515735 | 0.000000 | 30.515735 | 0 | 0 | 30.515735 |
| Branch I only | Success | 0.007262 | 0.017416 | 50.645549 | 30.515735 | 0.000000 | 30.515735 | 0 | 0 | 30.515735 |
| Branch II only | Search exhausted | — | 4.837909 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.143984 | 0.304131 | 65.797802 | 44.980972 | 2.500000 | 47.480972 | 1 | 1 | 57.480972 |
| Uniform I-III-II | Success | 0.007391 | 0.016836 | 50.645549 | 30.515735 | 0.000000 | 30.515735 | 0 | 0 | 30.515735 |
| Layered Branch I | Success | 0.007325 | 0.007371 | 50.415333 | 39.752905 | 0.000000 | 39.752905 | 0 | 0 | 39.752905 |
| Two entrance classes | Success | 0.007279 | 0.016924 | 50.645549 | 30.515735 | 0.000000 | 30.515735 | 0 | 0 | 30.515735 |
| First-feasible Branch I | Success | 0.007222 | 0.007268 | 50.415333 | 39.752905 | 0.000000 | 39.752905 | 0 | 0 | 39.752905 |
| Without prefixes | Success | 0.007290 | 0.016835 | 50.645549 | 30.515735 | 0.000000 | 30.515735 | 0 | 0 | 30.515735 |

### Case #35

[Scene input](benchmark/case_035.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.183864 | 0.285285 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |
| `HA*` | Success | 0.018276 | 0.018342 | 114.502234 | 62.171841 | 29.526587 | 91.698427 | 4 | 1 | 131.698427 |
| `CC-A*` | Timeout | — | 9.806804 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.010870 | 0.010923 | 114.502234 | 62.171841 | 29.526587 | 91.698427 | 4 | 1 | 131.698427 |
| `RRT*-Connect` | Success | 0.010993 | 1.018600 | 114.386647 | 72.102443 | 29.526587 | 101.629030 | 4 | 1 | 141.629030 |
| `BiRRT-HC` | Success | 0.010815 | 1.012443 | 114.554695 | 72.628815 | 9.508862 | 82.137677 | 1 | 1 | 92.137677 |
| `CC-PRM` | Success | 0.038853 | 0.539672 | 157.724225 | 115.328985 | 7.500000 | 122.828985 | 3 | 3 | 152.828985 |
| `HA*+CG` | Success | 0.021596 | 3.021839 | 114.502234 | 62.171841 | 29.526587 | 91.698427 | 4 | 1 | 131.698427 |
| `HA*+LIOM` | Success | 0.019486 | 3.915567 | 115.387224 | 56.306535 | 11.166029 | 67.472564 | 1 | 1 | 77.472564 |
| `C-MINLP` | Success | 0.755278 | 1.930236 | 115.054341 | 62.247774 | 29.526587 | 91.774360 | 4 | 1 | 131.774360 |
| Uniform I-II-III | Success | 0.428120 | 0.525731 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |
| Branch I only | Branch-I budget | — | 0.254374 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.187508 | 0.295967 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |
| Branch III only | Success | 0.083495 | 0.213502 | 124.082924 | 73.676198 | 2.500000 | 76.176198 | 1 | 1 | 86.176198 |
| Uniform I-III-II | Success | 0.335096 | 0.456827 | 124.082924 | 73.676198 | 2.500000 | 76.176198 | 1 | 1 | 86.176198 |
| Layered Branch I | Success | 0.186025 | 0.289479 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |
| Two entrance classes | Success | 0.188030 | 0.292868 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |
| First-feasible Branch I | Success | 0.189636 | 0.294115 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |
| Without prefixes | Success | 0.178522 | 0.276128 | 120.482096 | 68.846526 | 2.500000 | 71.346526 | 1 | 1 | 81.346526 |

### Case #36

[Scene input](benchmark/case_036.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.010117 | 0.025199 | 80.160842 | 45.815453 | 0.000000 | 45.815453 | 0 | 0 | 45.815453 |
| `HA*` | Success | 0.021958 | 0.022034 | 80.098220 | 51.851427 | 20.017724 | 71.869152 | 3 | 0 | 101.869152 |
| `CC-A*` | Success (incumbent) | 0.023226 | 0.273522 | 80.182164 | 43.519792 | 0.000000 | 43.519792 | 0 | 0 | 43.519792 |
| `BIAGT` | Success | 0.009679 | 0.009732 | 80.098220 | 51.851427 | 20.017724 | 71.869152 | 3 | 0 | 101.869152 |
| `RRT*-Connect` | Success | 0.009476 | 1.032674 | 80.098220 | 51.851427 | 20.017724 | 71.869152 | 3 | 0 | 101.869152 |
| `BiRRT-HC` | Success | 0.010906 | 1.012754 | 80.120169 | 56.479834 | 0.000000 | 56.479834 | 0 | 0 | 56.479834 |
| `CC-PRM` | Success | 0.010273 | 0.514125 | 80.139565 | 47.899201 | 0.000000 | 47.899201 | 0 | 0 | 47.899201 |
| `HA*+CG` | Success | 0.021822 | 0.509356 | 80.151499 | 53.328931 | 10.008862 | 63.337794 | 1 | 0 | 73.337794 |
| `HA*+LIOM` | Success | 0.022046 | 2.906040 | 80.115756 | 45.111975 | 4.376458 | 49.488433 | 0 | 0 | 49.488433 |
| `C-MINLP` | Success | 0.009393 | 2.445580 | 80.177471 | 43.517365 | 0.500020 | 44.017384 | 0 | 0 | 44.017384 |
| Uniform I-II-III | Success | 0.010217 | 0.025200 | 80.160842 | 45.815453 | 0.000000 | 45.815453 | 0 | 0 | 45.815453 |
| Branch I only | Success | 0.011128 | 0.056790 | 80.160842 | 45.815453 | 0.000000 | 45.815453 | 0 | 0 | 45.815453 |
| Branch II only | Timeout | — | 9.801264 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.040130 | 0.540565 | 83.247720 | 64.088064 | 2.500000 | 66.588064 | 1 | 1 | 76.588064 |
| Uniform I-III-II | Success | 0.010426 | 0.025303 | 80.160842 | 45.815453 | 0.000000 | 45.815453 | 0 | 0 | 45.815453 |
| Layered Branch I | Success | 0.010586 | 0.010646 | 80.138756 | 50.956730 | 0.000000 | 50.956730 | 0 | 0 | 50.956730 |
| Two entrance classes | Success | 0.010410 | 0.025426 | 80.160842 | 45.815453 | 0.000000 | 45.815453 | 0 | 0 | 45.815453 |
| First-feasible Branch I | Success | 0.010408 | 0.010460 | 80.138756 | 50.956730 | 0.000000 | 50.956730 | 0 | 0 | 50.956730 |
| Without prefixes | Success | 0.010238 | 0.025296 | 80.160842 | 45.815453 | 0.000000 | 45.815453 | 0 | 0 | 45.815453 |

### Case #37

[Scene input](benchmark/case_037.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.011245 | 0.020448 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |
| `HA*` | Success | 0.019926 | 0.020006 | 72.928589 | 50.089673 | 29.026587 | 79.116259 | 3 | 1 | 109.116259 |
| `CC-A*` | Success (incumbent) | 0.020780 | 0.271141 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |
| `BIAGT` | Success | 0.008222 | 0.008287 | 72.928589 | 50.089673 | 29.026587 | 79.116259 | 3 | 1 | 109.116259 |
| `RRT*-Connect` | Success | 0.012008 | 1.013508 | 93.971272 | 70.539928 | 39.535449 | 110.075377 | 6 | 2 | 170.075377 |
| `BiRRT-HC` | Success | 0.030194 | 1.053636 | 78.859491 | 68.149881 | 28.526587 | 96.676467 | 3 | 3 | 126.676467 |
| `CC-PRM` | Success | 0.030690 | 0.531944 | 164.908825 | 115.269722 | 5.000000 | 120.269722 | 2 | 2 | 140.269722 |
| `HA*+CG` | Success | 0.018697 | 0.608660 | 72.928589 | 50.089530 | 29.026587 | 79.116116 | 3 | 1 | 109.116116 |
| `HA*+LIOM` | Success | 0.020317 | 1.863072 | 72.928589 | 50.089673 | 29.026587 | 79.116259 | 3 | 1 | 109.116259 |
| `C-MINLP` | Success | 0.009175 | 1.360521 | 93.648842 | 50.253050 | 2.739066 | 52.992116 | 0 | 0 | 52.992116 |
| Uniform I-II-III | Success | 0.010925 | 0.020330 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |
| Branch I only | Success | 0.010870 | 0.020269 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |
| Branch II only | Search exhausted | — | 8.870071 | — | — | — | — | — | — | — |
| Branch III only | Success | 1.597678 | 1.929257 | 91.758372 | 76.918549 | 2.500000 | 79.418549 | 1 | 1 | 89.418549 |
| Uniform I-III-II | Success | 0.010623 | 0.019806 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |
| Layered Branch I | Success | 0.010323 | 0.010385 | 95.323169 | 63.615627 | 0.000000 | 63.615627 | 0 | 0 | 63.615627 |
| Two entrance classes | Success | 0.010298 | 0.019520 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |
| First-feasible Branch I | Success | 0.010238 | 0.010305 | 95.323169 | 63.615627 | 0.000000 | 63.615627 | 0 | 0 | 63.615627 |
| Without prefixes | Success | 0.010361 | 0.019523 | 99.510627 | 55.069539 | 0.000000 | 55.069539 | 0 | 0 | 55.069539 |

### Case #38

[Scene input](benchmark/case_038.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007801 | 0.014899 | 102.050261 | 56.489623 | 0.000000 | 56.489623 | 0 | 0 | 56.489623 |
| `HA*` | Success | 0.010577 | 0.010651 | 101.971965 | 62.399799 | 20.017724 | 82.417524 | 3 | 0 | 112.417524 |
| `CC-A*` | Success | 0.011308 | 0.187447 | 102.076289 | 54.466816 | 0.000000 | 54.466816 | 0 | 0 | 54.466816 |
| `BIAGT` | Success | 0.006453 | 0.006520 | 101.971965 | 62.399799 | 20.017724 | 82.417524 | 3 | 0 | 112.417524 |
| `RRT*-Connect` | Success | 0.006634 | 0.553029 | 101.971965 | 62.399799 | 20.017724 | 82.417524 | 3 | 0 | 112.417524 |
| `BiRRT-HC` | Success | 0.005163 | 0.722469 | 101.998373 | 65.806502 | 0.000000 | 65.806502 | 0 | 0 | 65.806502 |
| `CC-PRM` | Success | 0.005239 | 0.505603 | 102.021739 | 60.429244 | 0.000000 | 60.429244 | 0 | 0 | 60.429244 |
| `HA*+CG` | Success | 0.011429 | 0.367892 | 102.057984 | 62.740899 | 10.008862 | 72.749761 | 1 | 0 | 82.749761 |
| `HA*+LIOM` | Success | 0.010653 | 2.891501 | 102.065964 | 56.364784 | 1.038538 | 57.403322 | 0 | 0 | 57.403322 |
| `C-MINLP` | Success | 0.005359 | 2.416135 | 102.069617 | 54.463438 | 0.000000 | 54.463438 | 0 | 0 | 54.463438 |
| Uniform I-II-III | Success | 0.005931 | 0.013128 | 102.050261 | 56.489623 | 0.000000 | 56.489623 | 0 | 0 | 56.489623 |
| Branch I only | Success | 0.006723 | 0.013857 | 102.050261 | 56.489623 | 0.000000 | 56.489623 | 0 | 0 | 56.489623 |
| Branch II only | Search exhausted | — | 3.102980 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.087581 | 0.293734 | 118.037117 | 69.583119 | 2.500000 | 72.083119 | 1 | 1 | 82.083119 |
| Uniform I-III-II | Success | 0.005929 | 0.013787 | 102.050261 | 56.489623 | 0.000000 | 56.489623 | 0 | 0 | 56.489623 |
| Layered Branch I | Success | 0.006268 | 0.006330 | 102.021505 | 61.383826 | 0.000000 | 61.383826 | 0 | 0 | 61.383826 |
| Two entrance classes | Success | 0.005916 | 0.013127 | 102.050261 | 56.489623 | 0.000000 | 56.489623 | 0 | 0 | 56.489623 |
| First-feasible Branch I | Success | 0.005942 | 0.006004 | 102.021505 | 61.383826 | 0.000000 | 61.383826 | 0 | 0 | 61.383826 |
| Without prefixes | Success | 0.006038 | 0.013232 | 102.050261 | 56.489623 | 0.000000 | 56.489623 | 0 | 0 | 56.489623 |

### Case #39

[Scene input](benchmark/case_039.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006036 | 0.013769 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |
| `HA*` | Success | 0.012244 | 0.012313 | 133.999429 | 71.804779 | 29.526587 | 101.331365 | 4 | 1 | 141.331365 |
| `CC-A*` | Success (incumbent) | 0.011357 | 0.261634 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |
| `BIAGT` | Success | 0.006842 | 0.006895 | 108.568161 | 66.693379 | 20.017724 | 86.711103 | 3 | 0 | 116.711103 |
| `RRT*-Connect` | Success | 0.005131 | 0.541663 | 108.568161 | 66.693379 | 20.017724 | 86.711103 | 3 | 0 | 116.711103 |
| `BiRRT-HC` | Success | 0.006925 | 0.649747 | 109.498496 | 72.751800 | 0.000000 | 72.751800 | 0 | 0 | 72.751800 |
| `CC-PRM` | Success | 0.005374 | 0.505683 | 110.420259 | 64.264584 | 0.000000 | 64.264584 | 0 | 0 | 64.264584 |
| `HA*+CG` | Success | 0.012098 | 0.344766 | 134.001463 | 73.223204 | 19.517724 | 92.740929 | 2 | 1 | 112.740929 |
| `HA*+LIOM` | Success | 0.011856 | 3.476483 | 135.892013 | 67.504514 | 11.819427 | 79.323942 | 1 | 1 | 89.323942 |
| `C-MINLP` | Success | 0.005136 | 2.681052 | 108.568161 | 66.693379 | 20.017724 | 86.711103 | 3 | 0 | 116.711103 |
| Uniform I-II-III | Success | 0.006229 | 0.014029 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |
| Branch I only | Success | 0.007019 | 0.014727 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |
| Branch II only | Success | 0.146768 | 0.293401 | 154.502292 | 78.194971 | 2.500000 | 80.694971 | 1 | 1 | 90.694971 |
| Branch III only | Success | 0.027629 | 0.129016 | 121.980305 | 72.684313 | 2.500000 | 75.184313 | 1 | 1 | 85.184313 |
| Uniform I-III-II | Success | 0.006336 | 0.014133 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |
| Layered Branch I | Success | 0.006247 | 0.006312 | 110.419791 | 67.326406 | 0.000000 | 67.326406 | 0 | 0 | 67.326406 |
| Two entrance classes | Success | 0.006389 | 0.014216 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |
| First-feasible Branch I | Success | 0.006345 | 0.006413 | 110.419791 | 67.326406 | 0.000000 | 67.326406 | 0 | 0 | 67.326406 |
| Without prefixes | Success | 0.006180 | 0.013940 | 112.243488 | 60.607542 | 0.000000 | 60.607542 | 0 | 0 | 60.607542 |

### Case #40

[Scene input](benchmark/case_040.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.180016 | 0.264641 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |
| `HA*` | Success | 0.019166 | 0.019240 | 117.507281 | 62.962518 | 29.526587 | 92.489104 | 4 | 1 | 132.489104 |
| `CC-A*` | Timeout | — | 9.807087 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.011219 | 0.011276 | 117.507281 | 62.962518 | 29.526587 | 92.489104 | 4 | 1 | 132.489104 |
| `RRT*-Connect` | Success | 0.012486 | 1.020016 | 117.384642 | 73.587738 | 29.526587 | 103.114324 | 4 | 1 | 143.114324 |
| `BiRRT-HC` | Success | 0.011395 | 1.018144 | 117.560429 | 73.428953 | 9.508862 | 82.937815 | 1 | 1 | 92.937815 |
| `CC-PRM` | Success | 0.023920 | 0.524190 | 122.244967 | 80.769165 | 2.500000 | 83.269165 | 1 | 1 | 93.269165 |
| `HA*+CG` | Success | 0.018579 | 3.018832 | 117.507281 | 62.962518 | 29.526587 | 92.489104 | 4 | 1 | 132.489104 |
| `HA*+LIOM` | Success | 0.020722 | 4.016461 | 118.777824 | 56.866252 | 10.470482 | 67.336734 | 1 | 1 | 77.336734 |
| `C-MINLP` | Success | 0.915545 | 4.124627 | 119.131516 | 66.531760 | 30.026587 | 96.558347 | 5 | 1 | 146.558347 |
| Uniform I-II-III | Success | 0.443100 | 0.533672 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |
| Branch I only | Branch-I budget | — | 0.254001 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.252184 | 0.409703 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |
| Branch III only | Success | 0.152500 | 0.395948 | 127.083078 | 75.097348 | 2.500000 | 77.597348 | 1 | 1 | 87.597348 |
| Uniform I-III-II | Success | 0.338087 | 0.469025 | 127.083078 | 75.097348 | 2.500000 | 77.597348 | 1 | 1 | 87.597348 |
| Layered Branch I | Success | 0.192242 | 0.283928 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |
| Two entrance classes | Success | 0.179561 | 0.265325 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |
| First-feasible Branch I | Success | 0.181181 | 0.265481 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |
| Without prefixes | Success | 0.187565 | 0.279441 | 123.500273 | 69.637995 | 2.500000 | 72.137995 | 1 | 1 | 82.137995 |

### Case #41

[Scene input](benchmark/case_041.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005464 | 0.011003 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |
| `HA*` | Success | 0.008632 | 0.008688 | 131.844738 | 70.885537 | 29.526587 | 100.412123 | 4 | 1 | 140.412123 |
| `CC-A*` | Success | 0.009215 | 0.201904 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |
| `BIAGT` | Success | 0.004138 | 0.004182 | 109.290919 | 66.401651 | 20.017724 | 86.419375 | 3 | 0 | 116.419375 |
| `RRT*-Connect` | Success | 0.004606 | 0.435411 | 109.283114 | 67.493295 | 29.526587 | 97.019882 | 4 | 1 | 137.019882 |
| `BiRRT-HC` | Success | 0.003801 | 0.754506 | 110.314671 | 72.199517 | 0.000000 | 72.199517 | 0 | 0 | 72.199517 |
| `CC-PRM` | Success | 0.004896 | 0.505391 | 111.332021 | 65.709680 | 0.000000 | 65.709680 | 0 | 0 | 65.709680 |
| `HA*+CG` | Success | 0.010651 | 1.210638 | 131.847566 | 72.998894 | 19.517724 | 92.516618 | 2 | 1 | 112.516618 |
| `HA*+LIOM` | Success | 0.009481 | 3.596118 | 133.723278 | 66.946848 | 12.777794 | 79.724642 | 1 | 1 | 89.724642 |
| `C-MINLP` | Success | 0.006181 | 2.765076 | 113.207241 | 60.032249 | 0.500004 | 60.532253 | 0 | 0 | 60.532253 |
| Uniform I-II-III | Success | 0.004548 | 0.010187 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |
| Branch I only | Success | 0.004554 | 0.010229 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |
| Branch II only | Success | 0.146685 | 0.256121 | 147.803864 | 77.894028 | 2.500000 | 80.394028 | 1 | 1 | 90.394028 |
| Branch III only | Success | 0.069535 | 0.154992 | 122.687463 | 72.447927 | 2.500000 | 74.947927 | 1 | 1 | 84.947927 |
| Uniform I-III-II | Success | 0.004665 | 0.010535 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |
| Layered Branch I | Success | 0.004636 | 0.004679 | 111.331330 | 68.185935 | 0.000000 | 68.185935 | 0 | 0 | 68.185935 |
| Two entrance classes | Success | 0.004544 | 0.010279 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |
| First-feasible Branch I | Success | 0.006691 | 0.006760 | 111.331330 | 68.185935 | 0.000000 | 68.185935 | 0 | 0 | 68.185935 |
| Without prefixes | Success | 0.006457 | 0.014624 | 113.349343 | 61.541781 | 0.000000 | 61.541781 | 0 | 0 | 61.541781 |

### Case #42

[Scene input](benchmark/case_042.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.093342 | 0.108975 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |
| `HA*` | Success | 0.030662 | 0.030743 | 101.760369 | 65.420419 | 20.017724 | 85.438143 | 4 | 0 | 125.438143 |
| `CC-A*` | Success (incumbent) | 0.063211 | 0.313460 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |
| `BIAGT` | Success | 0.016084 | 0.016141 | 101.671153 | 65.624647 | 20.017724 | 85.642371 | 4 | 0 | 125.642371 |
| `RRT*-Connect` | Success | 0.011945 | 1.013258 | 103.501783 | 70.583904 | 30.026587 | 100.610491 | 5 | 0 | 150.610491 |
| `BiRRT-HC` | Success | 0.016682 | 1.023546 | 148.377507 | 109.356275 | 9.508862 | 118.865137 | 1 | 1 | 128.865137 |
| `CC-PRM` | Success | 0.041277 | 0.543696 | 114.034692 | 80.521944 | 0.000000 | 80.521944 | 0 | 0 | 80.521944 |
| `HA*+CG` | Success | 0.028267 | 3.028566 | 101.760369 | 65.420419 | 20.017724 | 85.438143 | 4 | 0 | 125.438143 |
| `HA*+LIOM` | Success | 0.028407 | 3.620159 | 101.852585 | 54.354995 | 1.288738 | 55.643734 | 0 | 0 | 55.643734 |
| `C-MINLP` | Success | 0.024829 | 3.068959 | 101.616768 | 67.352728 | 25.203071 | 92.555799 | 4 | 0 | 132.555799 |
| Uniform I-II-III | Success | 0.144524 | 0.169944 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |
| Branch I only | Success | 0.161111 | 0.177383 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |
| Branch II only | Search exhausted | — | 4.750570 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.144248 | 0.644454 | 134.031818 | 81.463457 | 2.500000 | 83.963457 | 1 | 1 | 93.963457 |
| Uniform I-III-II | Success | 0.097843 | 0.113668 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |
| Layered Branch I | Success | 0.015582 | 0.015645 | 104.001501 | 95.433489 | 0.000000 | 95.433489 | 0 | 0 | 95.433489 |
| Two entrance classes | Success | 0.098479 | 0.114284 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |
| First-feasible Branch I | Success | 0.096904 | 0.097016 | 101.605370 | 61.631771 | 0.000000 | 61.631771 | 0 | 0 | 61.631771 |
| Without prefixes | Success | 0.101003 | 0.116615 | 101.612335 | 59.113639 | 0.000000 | 59.113639 | 0 | 0 | 59.113639 |

### Case #43

[Scene input](benchmark/case_043.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007757 | 0.008742 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| `HA*` | Success | 0.013991 | 0.014082 | 138.634443 | 71.366008 | 29.526587 | 100.892595 | 4 | 1 | 140.892595 |
| `CC-A*` | Success (incumbent) | 0.013929 | 0.264251 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| `BIAGT` | Success | 0.008154 | 0.008220 | 138.634443 | 71.366008 | 29.526587 | 100.892595 | 4 | 1 | 140.892595 |
| `RRT*-Connect` | Success | 0.006382 | 0.868560 | 127.470830 | 80.735659 | 29.526587 | 110.262246 | 4 | 1 | 150.262246 |
| `BiRRT-HC` | Success | 0.006606 | 0.799782 | 128.207109 | 90.373913 | 9.508862 | 99.882775 | 1 | 1 | 109.882775 |
| `CC-PRM` | Success | 0.006912 | 0.507197 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| `HA*+CG` | Success | 0.014439 | 0.441907 | 138.636438 | 72.997151 | 19.517724 | 92.514875 | 2 | 1 | 112.514875 |
| `HA*+LIOM` | Success | 0.014145 | 4.188512 | 139.749854 | 67.650598 | 12.609255 | 80.259853 | 1 | 1 | 90.259853 |
| `C-MINLP` | Success | 0.006567 | 3.068413 | 132.904045 | 69.880692 | 1.713899 | 71.594591 | 0 | 0 | 71.594591 |
| Uniform I-II-III | Success | 0.008102 | 0.009098 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| Branch I only | Success | 0.008291 | 0.009554 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| Branch II only | Success | 0.156265 | 0.304260 | 153.068445 | 74.512623 | 2.500000 | 77.012623 | 1 | 1 | 87.012623 |
| Branch III only | Success | 0.182648 | 0.410629 | 139.642617 | 83.256131 | 2.500000 | 85.756131 | 1 | 1 | 95.756131 |
| Uniform I-III-II | Success | 0.008345 | 0.009347 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| Layered Branch I | Success | 0.008069 | 0.008143 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| Two entrance classes | Success | 0.007825 | 0.008815 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| First-feasible Branch I | Success | 0.007731 | 0.007788 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |
| Without prefixes | Success | 0.007713 | 0.008691 | 132.795168 | 82.288310 | 0.000000 | 82.288310 | 0 | 0 | 82.288310 |

### Case #44

[Scene input](benchmark/case_044.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.192082 | 0.437644 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |
| `HA*` | Success | 0.024484 | 0.024552 | 121.670776 | 76.760713 | 29.526587 | 106.287300 | 5 | 1 | 156.287300 |
| `CC-A*` | Success (incumbent) | 2.998714 | 3.251425 | 147.058886 | 121.145814 | 2.500000 | 123.645814 | 1 | 1 | 133.645814 |
| `BIAGT` | Success | 0.018457 | 0.018520 | 121.518326 | 70.653656 | 29.526587 | 100.180242 | 5 | 1 | 150.180242 |
| `RRT*-Connect` | Success | 0.013181 | 1.017014 | 120.925507 | 81.147926 | 39.535449 | 120.683375 | 6 | 1 | 180.683375 |
| `BiRRT-HC` | Success | 0.028389 | 1.035988 | 228.891125 | 155.953598 | 7.504431 | 163.458029 | 2 | 2 | 183.458029 |
| `CC-PRM` | Success | 0.020218 | 0.521888 | 130.785848 | 91.626204 | 2.500000 | 94.126204 | 1 | 1 | 104.126204 |
| `HA*+CG` | Success | 0.024471 | 3.024729 | 121.670776 | 76.760713 | 29.526587 | 106.287300 | 5 | 1 | 156.287300 |
| `HA*+LIOM` | Success | 0.024759 | 3.859173 | 121.867813 | 67.620425 | 9.959649 | 77.580074 | 1 | 1 | 87.580074 |
| `C-MINLP` | Success | 0.394484 | 4.003756 | 127.036682 | 53.086938 | 3.000399 | 56.087338 | 1 | 1 | 66.087338 |
| Uniform I-II-III | Success | 0.451472 | 0.709041 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |
| Branch I only | Branch-I budget | — | 0.254264 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.319435 | 0.657246 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |
| Branch III only | Success | 0.088621 | 0.196912 | 130.845378 | 76.039895 | 2.500000 | 78.539895 | 1 | 1 | 88.539895 |
| Uniform I-III-II | Success | 0.339710 | 0.450627 | 130.845378 | 76.039895 | 2.500000 | 78.539895 | 1 | 1 | 88.539895 |
| Layered Branch I | Success | 0.202056 | 0.459155 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |
| Two entrance classes | Success | 0.201610 | 0.458584 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |
| First-feasible Branch I | Success | 0.190469 | 0.435542 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |
| Without prefixes | Success | 0.192131 | 0.436504 | 131.097341 | 67.653375 | 2.500000 | 70.153375 | 1 | 1 | 80.153375 |

### Case #45

[Scene input](benchmark/case_045.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.008288 | 0.021046 | 80.102044 | 46.077426 | 0.000000 | 46.077426 | 0 | 0 | 46.077426 |
| `HA*` | Success | 0.017661 | 0.017730 | 80.061591 | 52.210183 | 20.017724 | 72.227907 | 3 | 0 | 102.227907 |
| `CC-A*` | Success (incumbent) | 0.018087 | 0.268383 | 80.115007 | 43.486240 | 0.000000 | 43.486240 | 0 | 0 | 43.486240 |
| `BIAGT` | Success | 0.007672 | 0.007728 | 80.061591 | 52.210183 | 20.017724 | 72.227907 | 3 | 0 | 102.227907 |
| `RRT*-Connect` | Success | 0.009317 | 1.017936 | 80.061591 | 52.210183 | 20.017724 | 72.227907 | 3 | 0 | 102.227907 |
| `BiRRT-HC` | Success | 0.009726 | 1.010661 | 80.077458 | 58.919463 | 0.000000 | 58.919463 | 0 | 0 | 58.919463 |
| `CC-PRM` | Success | 0.008313 | 0.510769 | 80.091473 | 49.795052 | 0.000000 | 49.795052 | 0 | 0 | 49.795052 |
| `HA*+CG` | Success | 0.015310 | 0.681844 | 80.077207 | 54.365278 | 10.008862 | 64.374140 | 1 | 0 | 74.374140 |
| `HA*+LIOM` | Success | 0.015503 | 2.802210 | 80.084359 | 45.717466 | 3.331966 | 49.049432 | 0 | 0 | 49.049432 |
| `C-MINLP` | Success | 0.007558 | 2.304865 | 80.113091 | 43.485175 | 0.500001 | 43.985175 | 0 | 0 | 43.985175 |
| Uniform I-II-III | Success | 0.008590 | 0.020907 | 80.102044 | 46.077426 | 0.000000 | 46.077426 | 0 | 0 | 46.077426 |
| Branch I only | Success | 0.009253 | 0.022017 | 80.102044 | 46.077426 | 0.000000 | 46.077426 | 0 | 0 | 46.077426 |
| Branch II only | Search exhausted | — | 5.095294 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.185918 | 0.376633 | 96.000464 | 59.347942 | 2.500000 | 61.847942 | 1 | 1 | 71.847942 |
| Uniform I-III-II | Success | 0.008561 | 0.021312 | 80.102044 | 46.077426 | 0.000000 | 46.077426 | 0 | 0 | 46.077426 |
| Layered Branch I | Success | 0.008601 | 0.008653 | 80.089385 | 51.451989 | 0.000000 | 51.451989 | 0 | 0 | 51.451989 |
| Two entrance classes | Success | 0.008740 | 0.021165 | 80.102044 | 46.077426 | 0.000000 | 46.077426 | 0 | 0 | 46.077426 |
| First-feasible Branch I | Success | 0.008812 | 0.008885 | 80.089385 | 51.451989 | 0.000000 | 51.451989 | 0 | 0 | 51.451989 |
| Without prefixes | Success | 0.008599 | 0.020900 | 80.102044 | 46.077426 | 0.000000 | 46.077426 | 0 | 0 | 46.077426 |

### Case #46

[Scene input](benchmark/case_046.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006109 | 0.014511 | 158.995995 | 84.690314 | 0.000000 | 84.690314 | 0 | 0 | 84.690314 |
| `HA*` | Success | 0.009278 | 0.009339 | 118.026847 | 61.803030 | 29.526587 | 91.329617 | 4 | 1 | 131.329617 |
| `CC-A*` | Success | 0.011176 | 0.241031 | 176.293874 | 63.013010 | 2.500000 | 65.513010 | 1 | 1 | 75.513010 |
| `BIAGT` | Success | 0.004147 | 0.004181 | 118.026847 | 61.803030 | 29.526587 | 91.329617 | 4 | 1 | 131.329617 |
| `RRT*-Connect` | Success | 0.004526 | 0.467299 | 118.024862 | 72.603449 | 29.526587 | 102.130035 | 4 | 1 | 142.130035 |
| `BiRRT-HC` | Success | 0.005928 | 0.534323 | 118.030584 | 79.330950 | 9.508862 | 88.839812 | 1 | 1 | 98.839812 |
| `CC-PRM` | Success | 0.005246 | 0.505559 | 121.946468 | 76.914717 | 2.500000 | 79.414717 | 1 | 1 | 89.414717 |
| `HA*+CG` | Success | 0.008514 | 0.568632 | 118.138105 | 64.442213 | 19.517724 | 83.959937 | 2 | 1 | 103.959937 |
| `HA*+LIOM` | Success | 0.007995 | 3.096699 | 119.675129 | 59.336245 | 8.217966 | 67.554212 | 1 | 1 | 77.554212 |
| `C-MINLP` | Success | 0.007165 | 6.605303 | 152.219909 | 51.697597 | 4.280896 | 55.978493 | 1 | 1 | 65.978493 |
| Uniform I-II-III | Success | 0.005791 | 0.014059 | 158.995995 | 84.690314 | 0.000000 | 84.690314 | 0 | 0 | 84.690314 |
| Branch I only | Success | 0.006190 | 0.014531 | 158.995995 | 84.690314 | 0.000000 | 84.690314 | 0 | 0 | 84.690314 |
| Branch II only | Success | 0.009998 | 0.015127 | 176.293874 | 63.013010 | 2.500000 | 65.513010 | 1 | 1 | 75.513010 |
| Branch III only | Success | 0.094722 | 0.183348 | 127.103016 | 73.619430 | 2.500000 | 76.119430 | 1 | 1 | 86.119430 |
| Uniform I-III-II | Success | 0.006409 | 0.014655 | 158.995995 | 84.690314 | 0.000000 | 84.690314 | 0 | 0 | 84.690314 |
| Layered Branch I | Success | 0.005605 | 0.005640 | 154.983902 | 92.667548 | 0.000000 | 92.667548 | 0 | 0 | 92.667548 |
| Two entrance classes | Success | 0.005572 | 0.014043 | 158.995995 | 84.690314 | 0.000000 | 84.690314 | 0 | 0 | 84.690314 |
| First-feasible Branch I | Success | 0.005795 | 0.005835 | 154.983902 | 92.667548 | 0.000000 | 92.667548 | 0 | 0 | 92.667548 |
| Without prefixes | Success | 0.005637 | 0.013909 | 158.995995 | 84.690314 | 0.000000 | 84.690314 | 0 | 0 | 84.690314 |

### Case #47

[Scene input](benchmark/case_047.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.279706 | 0.346782 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |
| `HA*` | Success | 0.022094 | 0.022152 | 123.766570 | 67.534564 | 29.526587 | 97.061150 | 4 | 1 | 137.061150 |
| `CC-A*` | Success (incumbent) | 7.123515 | 7.378945 | 136.769315 | 134.883097 | 2.500000 | 137.383097 | 1 | 1 | 147.383097 |
| `BIAGT` | Success | 0.012425 | 0.012474 | 123.766570 | 67.534564 | 29.526587 | 97.061150 | 4 | 1 | 137.061150 |
| `RRT*-Connect` | Success | 0.013036 | 1.019329 | 137.605378 | 97.451158 | 68.562035 | 166.013193 | 10 | 2 | 266.013193 |
| `BiRRT-HC` | Success | 0.019057 | 1.029748 | 124.444698 | 90.631943 | 17.013293 | 107.645236 | 3 | 3 | 137.645236 |
| `CC-PRM` | Success | 0.357905 | 0.859631 | 185.160906 | 125.619717 | 7.500000 | 133.119717 | 3 | 3 | 163.119717 |
| `HA*+CG` | Success | 0.019719 | 1.873912 | 123.768660 | 69.212504 | 19.517724 | 88.730228 | 2 | 1 | 108.730228 |
| `HA*+LIOM` | Success | 0.019152 | 4.178491 | 124.888496 | 62.712479 | 12.346265 | 75.058745 | 1 | 1 | 85.058745 |
| `C-MINLP` | Success | 0.744679 | 1.485602 | 137.250384 | 55.029634 | 3.012867 | 58.042501 | 1 | 1 | 68.042501 |
| Uniform I-II-III | Success | 0.433022 | 0.501991 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |
| Branch I only | Branch-I budget | — | 0.263539 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.183163 | 0.256651 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |
| Branch III only | Success | 0.150381 | 0.507129 | 126.807131 | 74.068831 | 2.500000 | 76.568831 | 1 | 1 | 86.568831 |
| Uniform I-III-II | Success | 0.410345 | 0.700580 | 126.807131 | 74.068831 | 2.500000 | 76.568831 | 1 | 1 | 86.568831 |
| Layered Branch I | Success | 0.187195 | 0.259111 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |
| Two entrance classes | Success | 0.184538 | 0.253391 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |
| First-feasible Branch I | Success | 0.287152 | 0.357351 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |
| Without prefixes | Success | 0.290375 | 0.362972 | 133.827185 | 75.347805 | 2.500000 | 77.847805 | 1 | 1 | 87.847805 |

### Case #48

[Scene input](benchmark/case_048.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006483 | 0.014707 | 113.083933 | 62.050933 | 0.000000 | 62.050933 | 0 | 0 | 62.050933 |
| `HA*` | Success | 0.032662 | 0.032777 | 113.678631 | 73.535044 | 25.203071 | 98.738114 | 4 | 0 | 138.738114 |
| `CC-A*` | Success | 0.012832 | 0.205269 | 113.109308 | 59.983374 | 0.000000 | 59.983374 | 0 | 0 | 59.983374 |
| `BIAGT` | Success | 0.007865 | 0.007920 | 113.094549 | 71.266706 | 20.017724 | 91.284430 | 4 | 0 | 131.284430 |
| `RRT*-Connect` | Success | 0.006978 | 0.741536 | 113.228532 | 75.658225 | 39.535449 | 115.193674 | 6 | 0 | 175.193674 |
| `BiRRT-HC` | Success | 0.013115 | 0.875142 | 171.008521 | 105.773705 | 14.513293 | 120.286999 | 2 | 2 | 140.286999 |
| `CC-PRM` | Success | 0.005828 | 0.507867 | 113.056271 | 65.923477 | 0.000000 | 65.923477 | 0 | 0 | 65.923477 |
| `HA*+CG` | Success | 0.032573 | 0.557417 | 113.546232 | 71.804682 | 7.847104 | 79.651787 | 1 | 0 | 89.651787 |
| `HA*+LIOM` | Success | 0.033799 | 2.807314 | 113.695154 | 71.260958 | 2.502534 | 73.763492 | 0 | 0 | 73.763492 |
| `C-MINLP` | Success | 0.008738 | 2.926535 | 113.218875 | 60.038066 | 0.000000 | 60.038066 | 0 | 0 | 60.038066 |
| Uniform I-II-III | Success | 0.006825 | 0.014931 | 113.083933 | 62.050933 | 0.000000 | 62.050933 | 0 | 0 | 62.050933 |
| Branch I only | Success | 0.006834 | 0.016985 | 113.083933 | 62.050933 | 0.000000 | 62.050933 | 0 | 0 | 62.050933 |
| Branch II only | Search exhausted | — | 2.584525 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.117871 | 0.234792 | 129.070820 | 75.156534 | 2.500000 | 77.656534 | 1 | 1 | 87.656534 |
| Uniform I-III-II | Success | 0.006745 | 0.015386 | 113.083933 | 62.050933 | 0.000000 | 62.050933 | 0 | 0 | 62.050933 |
| Layered Branch I | Success | 0.006955 | 0.007040 | 113.055990 | 66.969169 | 0.000000 | 66.969169 | 0 | 0 | 66.969169 |
| Two entrance classes | Success | 0.006801 | 0.015005 | 113.083933 | 62.050933 | 0.000000 | 62.050933 | 0 | 0 | 62.050933 |
| First-feasible Branch I | Success | 0.006720 | 0.006794 | 113.055990 | 66.969169 | 0.000000 | 66.969169 | 0 | 0 | 66.969169 |
| Without prefixes | Success | 0.007046 | 0.015265 | 113.083933 | 62.050933 | 0.000000 | 62.050933 | 0 | 0 | 62.050933 |

### Case #49

[Scene input](benchmark/case_049.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.080984 | 0.153261 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| `HA*` | Success | 0.012477 | 0.012533 | 110.610622 | 74.307732 | 25.203071 | 99.510802 | 5 | 1 | 149.510802 |
| `CC-A*` | Success (incumbent) | 0.075844 | 0.326470 | 109.606373 | 95.764788 | 2.500000 | 98.264788 | 1 | 1 | 108.264788 |
| `BIAGT` | Success | 0.008599 | 0.008643 | 105.349408 | 68.784575 | 29.526587 | 98.311161 | 4 | 1 | 138.311161 |
| `RRT*-Connect` | Success | 0.008833 | 0.523658 | 113.785967 | 99.951675 | 78.570898 | 178.522573 | 12 | 1 | 298.522573 |
| `BiRRT-HC` | Success | 0.006718 | 0.530844 | 148.530514 | 115.763924 | 26.517724 | 142.281648 | 5 | 5 | 192.281648 |
| `CC-PRM` | Success | 0.032723 | 0.533845 | 122.388814 | 94.264611 | 2.500000 | 96.764611 | 1 | 1 | 106.764611 |
| `HA*+CG` | Success | 0.013286 | 2.033724 | 110.633173 | 74.318181 | 12.351535 | 86.669716 | 2 | 1 | 106.669716 |
| `HA*+LIOM` | Success | 0.012497 | 3.302032 | 110.650725 | 66.269785 | 7.772713 | 74.042498 | 1 | 1 | 84.042498 |
| `C-MINLP` | Success | 7.249785 | 8.247331 | 137.087967 | 60.926572 | 5.751068 | 66.677640 | 1 | 1 | 76.677640 |
| Uniform I-II-III | Success | 0.084750 | 0.158782 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Branch I only | Search exhausted | — | 0.004900 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 1.220247 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.034221 | 0.106515 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Uniform I-III-II | Success | 0.038548 | 0.111067 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Layered Branch I | Success | 0.083338 | 0.157185 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Two entrance classes | Success | 0.081745 | 0.155050 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| First-feasible Branch I | Success | 0.083611 | 0.158016 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |
| Without prefixes | Success | 0.081762 | 0.153551 | 115.530354 | 69.621373 | 2.500000 | 72.121373 | 1 | 1 | 82.121373 |

### Case #50

[Scene input](benchmark/case_050.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006739 | 0.015432 | 122.932632 | 66.198501 | 0.000000 | 66.198501 | 0 | 0 | 66.198501 |
| `HA*` | Success | 0.013766 | 0.013852 | 144.931174 | 74.433642 | 29.526587 | 103.960229 | 4 | 1 | 143.960229 |
| `CC-A*` | Success (incumbent) | 0.013215 | 0.263518 | 125.430959 | 66.144142 | 0.000000 | 66.144142 | 0 | 0 | 66.144142 |
| `BIAGT` | Success | 0.005954 | 0.006014 | 119.394874 | 72.427466 | 20.017724 | 92.445190 | 3 | 0 | 122.445190 |
| `RRT*-Connect` | Success | 0.005865 | 0.663311 | 119.394874 | 72.427466 | 20.017724 | 92.445190 | 3 | 0 | 122.445190 |
| `BiRRT-HC` | Success | 0.006319 | 0.736710 | 120.294910 | 80.027570 | 0.000000 | 80.027570 | 0 | 0 | 80.027570 |
| `CC-PRM` | Success | 0.006690 | 0.506973 | 121.183889 | 71.582981 | 0.000000 | 71.582981 | 0 | 0 | 71.582981 |
| `HA*+CG` | Success | 0.013875 | 0.521568 | 144.933173 | 76.185888 | 19.517724 | 95.703613 | 2 | 1 | 115.703613 |
| `HA*+LIOM` | Success | 0.013890 | 3.864492 | 146.858196 | 69.190751 | 11.335101 | 80.525852 | 1 | 1 | 90.525852 |
| `C-MINLP` | Success | 0.006016 | 3.165970 | 122.786608 | 64.821933 | 0.500000 | 65.321933 | 0 | 0 | 65.321933 |
| Uniform I-II-III | Success | 0.007209 | 0.015950 | 122.932632 | 66.198501 | 0.000000 | 66.198501 | 0 | 0 | 66.198501 |
| Branch I only | Success | 0.007969 | 0.017023 | 122.932632 | 66.198501 | 0.000000 | 66.198501 | 0 | 0 | 66.198501 |
| Branch II only | Success | 0.158077 | 0.323259 | 165.520499 | 80.952909 | 2.500000 | 83.452909 | 1 | 1 | 93.452909 |
| Branch III only | Success | 0.022753 | 0.139645 | 132.828865 | 78.435411 | 2.500000 | 80.935411 | 1 | 1 | 90.935411 |
| Uniform I-III-II | Success | 0.007037 | 0.015793 | 122.932632 | 66.198501 | 0.000000 | 66.198501 | 0 | 0 | 66.198501 |
| Layered Branch I | Success | 0.007150 | 0.007228 | 121.182922 | 73.474720 | 0.000000 | 73.474720 | 0 | 0 | 73.474720 |
| Two entrance classes | Success | 0.007173 | 0.015912 | 122.932632 | 66.198501 | 0.000000 | 66.198501 | 0 | 0 | 66.198501 |
| First-feasible Branch I | Success | 0.006836 | 0.006908 | 121.182922 | 73.474720 | 0.000000 | 73.474720 | 0 | 0 | 73.474720 |
| Without prefixes | Success | 0.007031 | 0.016060 | 122.932632 | 66.198501 | 0.000000 | 66.198501 | 0 | 0 | 66.198501 |

### Case #51

[Scene input](benchmark/case_051.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.141772 | 0.278171 | 143.964956 | 69.330842 | 2.500000 | 71.830842 | 1 | 1 | 81.830842 |
| `HA*` | Success | 0.012842 | 0.012925 | 133.802922 | 67.389680 | 29.526587 | 96.916267 | 4 | 1 | 136.916267 |
| `CC-A*` | Success (incumbent) | 0.040856 | 0.291233 | 163.377164 | 120.311610 | 2.500000 | 122.811610 | 1 | 1 | 132.811610 |
| `BIAGT` | Success | 0.007020 | 0.007084 | 133.802922 | 67.389680 | 29.526587 | 96.916267 | 4 | 1 | 136.916267 |
| `RRT*-Connect` | Success | 0.008169 | 0.629137 | 143.866946 | 105.672048 | 73.062035 | 178.734083 | 11 | 5 | 288.734083 |
| `BiRRT-HC` | Success | 0.007687 | 0.677910 | 187.756267 | 110.864150 | 12.008862 | 122.873012 | 2 | 2 | 142.873012 |
| `CC-PRM` | Success | 0.016115 | 0.517154 | 139.038634 | 90.904875 | 2.500000 | 93.404875 | 1 | 1 | 103.404875 |
| `HA*+CG` | Success | 0.012823 | 0.557371 | 133.835065 | 68.709519 | 19.517724 | 88.227243 | 2 | 1 | 108.227243 |
| `HA*+LIOM` | Success | 0.012653 | 3.260878 | 135.104787 | 63.453606 | 10.156915 | 73.610522 | 1 | 1 | 83.610522 |
| `C-MINLP` | Success | 0.025396 | 3.802056 | 153.220875 | 68.157416 | 25.203071 | 93.360487 | 4 | 1 | 133.360487 |
| Uniform I-II-III | Success | 0.055268 | 0.063931 | 199.530576 | 115.280743 | 0.000000 | 115.280743 | 0 | 0 | 115.280743 |
| Branch I only | Success | 0.091917 | 0.101625 | 199.530576 | 115.280743 | 0.000000 | 115.280743 | 0 | 0 | 115.280743 |
| Branch II only | Success | 0.210183 | 0.376107 | 143.964956 | 69.330842 | 2.500000 | 71.830842 | 1 | 1 | 81.830842 |
| Branch III only | Success | 0.070137 | 0.209966 | 145.637002 | 84.208964 | 2.500000 | 86.708964 | 1 | 1 | 96.708964 |
| Uniform I-III-II | Success | 0.056346 | 0.064345 | 199.530576 | 115.280743 | 0.000000 | 115.280743 | 0 | 0 | 115.280743 |
| Layered Branch I | Success | 0.151262 | 0.290878 | 143.964956 | 69.330842 | 2.500000 | 71.830842 | 1 | 1 | 81.830842 |
| Two entrance classes | Success | 0.151536 | 0.291976 | 143.964956 | 69.330842 | 2.500000 | 71.830842 | 1 | 1 | 81.830842 |
| First-feasible Branch I | Success | 0.140918 | 0.272269 | 143.964956 | 69.330842 | 2.500000 | 71.830842 | 1 | 1 | 81.830842 |
| Without prefixes | Success | 0.141437 | 0.272928 | 143.964956 | 69.330842 | 2.500000 | 71.830842 | 1 | 1 | 81.830842 |

### Case #52

[Scene input](benchmark/case_052.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.289635 | 0.410334 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |
| `HA*` | Success | 0.046578 | 0.046687 | 113.363517 | 73.683856 | 30.026587 | 103.710443 | 5 | 1 | 153.710443 |
| `CC-A*` | Timeout | — | 9.807398 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.021417 | 0.021484 | 139.934695 | 78.445361 | 39.035449 | 117.480809 | 5 | 1 | 167.480809 |
| `RRT*-Connect` | Success | 0.016068 | 1.023194 | 133.066693 | 89.594187 | 51.544311 | 141.138498 | 8 | 2 | 221.138498 |
| `BiRRT-HC` | Success | 0.018109 | 1.020682 | 140.155934 | 90.271934 | 28.526587 | 118.798520 | 3 | 3 | 148.798520 |
| `CC-PRM` | Success | 0.069032 | 0.570354 | 123.344874 | 89.397415 | 2.500000 | 91.897415 | 1 | 1 | 101.897415 |
| `HA*+CG` | Success | 0.047113 | 1.839746 | 113.480260 | 89.595439 | 17.355966 | 106.951405 | 2 | 1 | 126.951405 |
| `HA*+LIOM` | Success | 0.048255 | 3.906978 | 113.664008 | 64.247208 | 9.383600 | 73.630808 | 1 | 1 | 83.630808 |
| `C-MINLP` | Success | 0.344501 | 1.090970 | 134.074666 | 55.301647 | 3.249722 | 58.551369 | 1 | 1 | 68.551369 |
| Uniform I-II-III | Success | 0.444988 | 0.569249 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |
| Branch I only | Branch-I budget | — | 0.253825 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.194564 | 0.317647 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |
| Branch III only | Success | 0.152740 | 0.606772 | 120.627279 | 71.641292 | 2.500000 | 74.141292 | 1 | 1 | 84.141292 |
| Uniform I-III-II | Success | 0.406267 | 0.688961 | 120.627279 | 71.641292 | 2.500000 | 74.141292 | 1 | 1 | 84.141292 |
| Layered Branch I | Success | 0.200026 | 0.321419 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |
| Two entrance classes | Success | 0.190681 | 0.310388 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |
| First-feasible Branch I | Success | 0.291107 | 0.408388 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |
| Without prefixes | Success | 0.304103 | 0.429579 | 131.289305 | 75.609466 | 2.500000 | 78.109466 | 1 | 1 | 88.109466 |

### Case #53

[Scene input](benchmark/case_053.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.322553 | 0.478463 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |
| `HA*` | Success | 0.016551 | 0.016615 | 70.355454 | 49.340222 | 29.526587 | 78.866809 | 4 | 1 | 118.866809 |
| `CC-A*` | Success (incumbent) | 0.153366 | 0.403757 | 74.930281 | 73.562479 | 2.500000 | 76.062479 | 1 | 1 | 86.062479 |
| `BIAGT` | Success | 0.007104 | 0.007152 | 70.355454 | 49.340222 | 29.526587 | 78.866809 | 4 | 1 | 118.866809 |
| `RRT*-Connect` | Success | 0.006808 | 1.013929 | 68.642767 | 50.660958 | 29.526587 | 80.187544 | 4 | 1 | 120.187544 |
| `BiRRT-HC` | Success | 0.009257 | 1.016469 | 68.896908 | 60.233719 | 9.508862 | 69.742581 | 1 | 1 | 79.742581 |
| `CC-PRM` | Success | 0.008153 | 0.508566 | 73.091925 | 58.992214 | 2.500000 | 61.492214 | 1 | 1 | 71.492214 |
| `HA*+CG` | Success | 0.015407 | 0.971313 | 70.357687 | 49.642686 | 19.517724 | 69.160410 | 2 | 1 | 89.160410 |
| `HA*+LIOM` | Success | 0.019965 | 2.588327 | 71.397641 | 43.314413 | 13.764119 | 57.078532 | 1 | 1 | 67.078532 |
| `C-MINLP` | Success | 0.043780 | 3.182720 | 97.189234 | 46.590570 | 6.477122 | 53.067692 | 1 | 1 | 63.067692 |
| Uniform I-II-III | Success | 0.346953 | 0.511550 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |
| Branch I only | Search exhausted | — | 0.013191 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.330610 | 0.489763 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |
| Branch III only | Success | 0.183363 | 0.344932 | 83.210364 | 51.376244 | 2.500000 | 53.876244 | 1 | 1 | 63.876244 |
| Uniform I-III-II | Success | 0.196172 | 0.370093 | 83.210364 | 51.376244 | 2.500000 | 53.876244 | 1 | 1 | 63.876244 |
| Layered Branch I | Success | 0.338683 | 0.501827 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |
| Two entrance classes | Success | 0.324089 | 0.479982 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |
| First-feasible Branch I | Success | 0.321698 | 0.475760 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |
| Without prefixes | Success | 0.335338 | 0.499115 | 79.078604 | 53.971825 | 2.500000 | 56.471825 | 1 | 1 | 66.471825 |

### Case #54

[Scene input](benchmark/case_054.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.013539 | 0.033637 | 100.108200 | 55.104201 | 0.000000 | 55.104201 | 0 | 0 | 55.104201 |
| `HA*` | Success | 0.022662 | 0.022739 | 97.019125 | 61.934132 | 20.017724 | 81.951856 | 3 | 0 | 111.951856 |
| `CC-A*` | Success (incumbent) | 0.023990 | 0.274319 | 102.132248 | 54.494786 | 0.000000 | 54.494786 | 0 | 0 | 54.494786 |
| `BIAGT` | Success | 0.012771 | 0.012827 | 97.019125 | 61.934132 | 20.017724 | 81.951856 | 3 | 0 | 111.951856 |
| `RRT*-Connect` | Success | 0.013286 | 1.022246 | 97.019125 | 61.934132 | 20.017724 | 81.951856 | 3 | 0 | 111.951856 |
| `BiRRT-HC` | Success | 0.013197 | 1.025803 | 97.809594 | 71.342267 | 0.000000 | 71.342267 | 0 | 0 | 71.342267 |
| `CC-PRM` | Success | 0.011804 | 0.518774 | 98.586751 | 63.690255 | 0.000000 | 63.690255 | 0 | 0 | 63.690255 |
| `HA*+CG` | Success | 0.022580 | 1.926293 | 97.027516 | 62.120022 | 10.008862 | 72.128884 | 1 | 0 | 82.128884 |
| `HA*+LIOM` | Success | 0.022576 | 3.516004 | 97.128350 | 54.689095 | 4.987604 | 59.676698 | 0 | 0 | 59.676698 |
| `C-MINLP` | Success | 0.014094 | 3.054448 | 99.987426 | 53.422342 | 0.500002 | 53.922344 | 0 | 0 | 53.922344 |
| Uniform I-II-III | Success | 0.012864 | 0.032819 | 100.108200 | 55.104201 | 0.000000 | 55.104201 | 0 | 0 | 55.104201 |
| Branch I only | Success | 0.012846 | 0.067787 | 100.108200 | 55.104201 | 0.000000 | 55.104201 | 0 | 0 | 55.104201 |
| Branch II only | Search exhausted | — | 5.099852 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.020566 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.013000 | 0.033022 | 100.108200 | 55.104201 | 0.000000 | 55.104201 | 0 | 0 | 55.104201 |
| Layered Branch I | Success | 0.012807 | 0.012872 | 98.586244 | 63.819111 | 0.000000 | 63.819111 | 0 | 0 | 63.819111 |
| Two entrance classes | Success | 0.012852 | 0.032632 | 100.108200 | 55.104201 | 0.000000 | 55.104201 | 0 | 0 | 55.104201 |
| First-feasible Branch I | Success | 0.012721 | 0.012788 | 98.586244 | 63.819111 | 0.000000 | 63.819111 | 0 | 0 | 63.819111 |
| Without prefixes | Success | 0.012807 | 0.032949 | 100.108200 | 55.104201 | 0.000000 | 55.104201 | 0 | 0 | 55.104201 |

### Case #55

[Scene input](benchmark/case_055.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.343056 | 0.502928 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| `HA*` | Success | 0.015236 | 0.015304 | 68.828640 | 41.908871 | 29.026587 | 70.935458 | 3 | 1 | 100.935458 |
| `CC-A*` | Success (incumbent) | 0.732224 | 0.983030 | 72.153837 | 90.816726 | 2.500000 | 93.316726 | 1 | 1 | 103.316726 |
| `BIAGT` | Success | 0.006896 | 0.006950 | 68.228420 | 48.037734 | 29.526587 | 77.564320 | 4 | 1 | 117.564320 |
| `RRT*-Connect` | Success | 0.006852 | 1.017126 | 67.468736 | 48.524282 | 29.526587 | 78.050869 | 4 | 1 | 118.050869 |
| `BiRRT-HC` | Success | 0.009535 | 1.020603 | 67.596066 | 55.706303 | 9.508862 | 65.215165 | 1 | 1 | 75.215165 |
| `CC-PRM` | Success | 0.007588 | 0.509040 | 71.654140 | 54.212540 | 2.500000 | 56.712540 | 1 | 1 | 66.712540 |
| `HA*+CG` | Success | 0.015028 | 0.537354 | 68.828640 | 41.908871 | 29.026587 | 70.935458 | 3 | 1 | 100.935458 |
| `HA*+LIOM` | Success | 0.016685 | 2.338436 | 68.544136 | 42.625368 | 11.051869 | 53.677237 | 1 | 1 | 63.677237 |
| `C-MINLP` | Success | 0.022691 | 0.997214 | 116.918320 | 47.387847 | 5.485927 | 52.873774 | 1 | 1 | 62.873774 |
| Uniform I-II-III | Success | 0.356160 | 0.529283 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Branch I only | Search exhausted | — | 0.012321 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.352583 | 0.518384 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Branch III only | Success | 0.247515 | 0.515936 | 80.530303 | 51.459654 | 2.500000 | 53.959654 | 1 | 1 | 63.959654 |
| Uniform I-III-II | Success | 0.189527 | 0.359913 | 80.530303 | 51.459654 | 2.500000 | 53.959654 | 1 | 1 | 63.959654 |
| Layered Branch I | Success | 0.360737 | 0.531547 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Two entrance classes | Success | 0.363730 | 0.537291 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| First-feasible Branch I | Success | 0.360648 | 0.532620 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Without prefixes | Success | 0.366158 | 0.531383 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |

### Case #56

[Scene input](benchmark/case_056.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.148368 | 0.378018 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| `HA*` | Success | 0.024948 | 0.025041 | 165.528191 | 100.629150 | 30.026587 | 130.655737 | 5 | 1 | 180.655737 |
| `CC-A*` | Success (incumbent) | 0.277925 | 0.528686 | 172.260687 | 104.413744 | 2.500000 | 106.913744 | 1 | 1 | 116.913744 |
| `BIAGT` | Success | 0.016792 | 0.016867 | 181.521019 | 91.541729 | 29.526587 | 121.068316 | 4 | 1 | 161.068316 |
| `RRT*-Connect` | Success | 0.010411 | 0.803804 | 179.843823 | 113.482116 | 58.553173 | 172.035290 | 8 | 2 | 252.035290 |
| `BiRRT-HC` | Success | 0.012143 | 0.920674 | 178.007655 | 119.901596 | 17.013293 | 136.914889 | 3 | 3 | 166.914889 |
| `CC-PRM` | Success | 0.022450 | 0.524112 | 177.028427 | 111.338333 | 2.500000 | 113.838333 | 1 | 1 | 123.838333 |
| `HA*+CG` | Success | 0.025053 | 0.882157 | 165.558558 | 105.529911 | 17.355966 | 122.885877 | 2 | 1 | 142.885877 |
| `HA*+LIOM` | Success | 0.024612 | 4.993052 | 165.916867 | 90.106786 | 11.755306 | 101.862092 | 1 | 1 | 111.862092 |
| `C-MINLP` | Success | 7.884880 | 9.523489 | 237.788467 | 104.906130 | 39.535449 | 144.441579 | 6 | 3 | 204.441579 |
| Uniform I-II-III | Success | 0.148735 | 0.376620 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| Branch I only | Search exhausted | — | 0.008664 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 1.339872 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.088235 | 0.465864 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| Uniform I-III-II | Success | 0.096122 | 0.335059 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| Layered Branch I | Success | 0.150806 | 0.390891 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| Two entrance classes | Success | 0.148591 | 0.388454 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| First-feasible Branch I | Success | 0.156054 | 0.397583 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |
| Without prefixes | Success | 0.154540 | 0.395173 | 171.956585 | 97.543983 | 2.500000 | 100.043983 | 1 | 1 | 110.043983 |

### Case #57

[Scene input](benchmark/case_057.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.010461 | 0.022080 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| `HA*` | Success | 0.015239 | 0.015321 | 131.957951 | 79.182975 | 20.017724 | 99.200699 | 3 | 0 | 129.200699 |
| `CC-A*` | Success (incumbent) | 0.015956 | 0.266443 | 132.179892 | 69.518618 | 0.000000 | 69.518618 | 0 | 0 | 69.518618 |
| `BIAGT` | Success | 0.007566 | 0.007632 | 131.957951 | 79.182975 | 20.017724 | 99.200699 | 3 | 0 | 129.200699 |
| `RRT*-Connect` | Success | 0.007890 | 0.833925 | 131.957951 | 79.182975 | 20.017724 | 99.200699 | 3 | 0 | 129.200699 |
| `BiRRT-HC` | Success | 0.010051 | 1.015099 | 132.012223 | 87.953869 | 0.000000 | 87.953869 | 0 | 0 | 87.953869 |
| `CC-PRM` | Success | 0.007475 | 0.507857 | 132.060982 | 79.934483 | 0.000000 | 79.934483 | 0 | 0 | 79.934483 |
| `HA*+CG` | Success | 0.015471 | 0.456642 | 132.048866 | 78.509366 | 10.008862 | 88.518228 | 1 | 0 | 98.518228 |
| `HA*+LIOM` | Success | 0.015171 | 4.498351 | 132.070252 | 71.609138 | 4.417548 | 76.026686 | 0 | 0 | 76.026686 |
| `C-MINLP` | Success | 0.007606 | 3.552088 | 132.165035 | 69.511147 | 0.000000 | 69.511147 | 0 | 0 | 69.511147 |
| Uniform I-II-III | Success | 0.008093 | 0.019765 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| Branch I only | Success | 0.009715 | 0.022403 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| Branch II only | Search exhausted | — | 0.935229 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.039993 | 0.201024 | 147.859103 | 86.522089 | 2.500000 | 89.022089 | 1 | 1 | 99.022089 |
| Uniform I-III-II | Success | 0.008120 | 0.019847 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| Layered Branch I | Success | 0.008168 | 0.009058 | 132.060891 | 79.947870 | 0.000000 | 79.947870 | 0 | 0 | 79.947870 |
| Two entrance classes | Success | 0.008132 | 0.019773 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| First-feasible Branch I | Success | 0.008108 | 0.008163 | 132.060891 | 79.947870 | 0.000000 | 79.947870 | 0 | 0 | 79.947870 |
| Without prefixes | Success | 0.008302 | 0.019831 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |

### Case #58

[Scene input](benchmark/case_058.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.019146 | 0.041282 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |
| `HA*` | Success | 0.036408 | 0.036502 | 109.796713 | 70.967652 | 20.017724 | 90.985376 | 4 | 0 | 130.985376 |
| `CC-A*` | Success (incumbent) | 0.028813 | 0.279201 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |
| `BIAGT` | Success | 0.017417 | 0.017479 | 102.368318 | 64.657580 | 20.017724 | 84.675304 | 3 | 0 | 114.675304 |
| `RRT*-Connect` | Success | 0.018433 | 1.023390 | 102.443038 | 73.814389 | 49.044311 | 122.858700 | 7 | 1 | 192.858700 |
| `BiRRT-HC` | Success | 0.016815 | 1.021578 | 107.583045 | 84.715011 | 0.000000 | 84.715011 | 0 | 0 | 84.715011 |
| `CC-PRM` | Success | 0.081275 | 0.584051 | 142.263021 | 105.719109 | 5.000000 | 110.719109 | 2 | 2 | 130.719109 |
| `HA*+CG` | Success | 0.036021 | 3.036441 | 109.796713 | 70.967652 | 20.017724 | 90.985376 | 4 | 0 | 130.985376 |
| `HA*+LIOM` | Success | 0.036008 | 3.930664 | 109.777598 | 62.952727 | 0.508642 | 63.461369 | 0 | 0 | 63.461369 |
| `C-MINLP` | Success | 0.015253 | 3.325880 | 105.889938 | 56.373598 | 0.000000 | 56.373598 | 0 | 0 | 56.373598 |
| Uniform I-II-III | Success | 0.017976 | 0.039753 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |
| Branch I only | Success | 0.018120 | 0.039696 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |
| Branch II only | Search exhausted | — | 4.133324 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.016721 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.018361 | 0.042327 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |
| Layered Branch I | Success | 0.019021 | 0.019093 | 105.302062 | 57.699978 | 0.000000 | 57.699978 | 0 | 0 | 57.699978 |
| Two entrance classes | Success | 0.018590 | 0.040527 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |
| First-feasible Branch I | Success | 0.017875 | 0.017957 | 105.302062 | 57.699978 | 0.000000 | 57.699978 | 0 | 0 | 57.699978 |
| Without prefixes | Success | 0.017771 | 0.039271 | 107.317711 | 57.087518 | 0.000000 | 57.087518 | 0 | 0 | 57.087518 |

### Case #59

[Scene input](benchmark/case_059.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005939 | 0.013326 | 101.790947 | 56.332172 | 0.000000 | 56.332172 | 0 | 0 | 56.332172 |
| `HA*` | Success | 0.011845 | 0.011924 | 101.711472 | 62.233877 | 20.017724 | 82.251602 | 3 | 0 | 112.251602 |
| `CC-A*` | Success | 0.012702 | 0.183062 | 101.817342 | 54.337356 | 0.000000 | 54.337356 | 0 | 0 | 54.337356 |
| `BIAGT` | Success | 0.006040 | 0.006103 | 101.711472 | 62.233877 | 20.017724 | 82.251602 | 3 | 0 | 112.251602 |
| `RRT*-Connect` | Success | 0.008396 | 0.571978 | 101.711472 | 62.233877 | 20.017724 | 82.251602 | 3 | 0 | 112.251602 |
| `BiRRT-HC` | Success | 0.006168 | 0.880516 | 101.738202 | 65.528311 | 0.000000 | 65.528311 | 0 | 0 | 65.528311 |
| `CC-PRM` | Success | 0.006968 | 0.507928 | 101.761867 | 60.314944 | 0.000000 | 60.314944 | 0 | 0 | 60.314944 |
| `HA*+CG` | Success | 0.010632 | 0.822806 | 101.790635 | 63.984217 | 10.008862 | 73.993079 | 1 | 0 | 83.993079 |
| `HA*+LIOM` | Success | 0.010459 | 3.251601 | 101.843844 | 55.370608 | 0.835953 | 56.206562 | 0 | 0 | 56.206562 |
| `C-MINLP` | Success | 0.005129 | 2.615589 | 101.853665 | 54.355462 | 0.000000 | 54.355462 | 0 | 0 | 54.355462 |
| Uniform I-II-III | Success | 0.006255 | 0.013748 | 101.790947 | 56.332172 | 0.000000 | 56.332172 | 0 | 0 | 56.332172 |
| Branch I only | Success | 0.006834 | 0.014310 | 101.790947 | 56.332172 | 0.000000 | 56.332172 | 0 | 0 | 56.332172 |
| Branch II only | Search exhausted | — | 3.382569 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.050982 | 0.158657 | 117.777754 | 69.418363 | 2.500000 | 71.918363 | 1 | 1 | 81.918363 |
| Uniform I-III-II | Success | 0.006129 | 0.013706 | 101.790947 | 56.332172 | 0.000000 | 56.332172 | 0 | 0 | 56.332172 |
| Layered Branch I | Success | 0.006255 | 0.006307 | 101.761664 | 61.203531 | 0.000000 | 61.203531 | 0 | 0 | 61.203531 |
| Two entrance classes | Success | 0.005910 | 0.013522 | 101.790947 | 56.332172 | 0.000000 | 56.332172 | 0 | 0 | 56.332172 |
| First-feasible Branch I | Success | 0.006306 | 0.006357 | 101.761664 | 61.203531 | 0.000000 | 61.203531 | 0 | 0 | 61.203531 |
| Without prefixes | Success | 0.006205 | 0.013662 | 101.790947 | 56.332172 | 0.000000 | 56.332172 | 0 | 0 | 56.332172 |

### Case #60

[Scene input](benchmark/case_060.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.011258 | 0.030181 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |
| `HA*` | Success | 0.017822 | 0.017893 | 111.870295 | 69.049680 | 20.017724 | 89.067405 | 3 | 0 | 119.067405 |
| `CC-A*` | Success (incumbent) | 0.018782 | 0.269029 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |
| `BIAGT` | Success | 0.010229 | 0.010284 | 111.870295 | 69.049680 | 20.017724 | 89.067405 | 3 | 0 | 119.067405 |
| `RRT*-Connect` | Success | 0.010754 | 1.022908 | 111.617692 | 71.159650 | 29.526587 | 100.686237 | 4 | 1 | 140.686237 |
| `BiRRT-HC` | Success | 0.010317 | 1.026035 | 112.529016 | 78.554045 | 9.508862 | 88.062907 | 1 | 1 | 98.062907 |
| `CC-PRM` | Success | 0.010480 | 0.513929 | 114.191518 | 71.265145 | 0.000000 | 71.265145 | 0 | 0 | 71.265145 |
| `HA*+CG` | Success | 0.017886 | 2.582620 | 111.933756 | 72.077875 | 10.008862 | 82.086737 | 1 | 0 | 92.086737 |
| `HA*+LIOM` | Success | 0.018238 | 3.310791 | 111.911525 | 62.587012 | 5.001729 | 67.588741 | 0 | 0 | 67.588741 |
| `C-MINLP` | Success | 0.010333 | 3.063248 | 111.870295 | 69.049680 | 20.017724 | 89.067405 | 3 | 0 | 119.067405 |
| Uniform I-II-III | Success | 0.011685 | 0.030324 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |
| Branch I only | Success | 0.012200 | 0.031580 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |
| Branch II only | Search exhausted | — | 4.384506 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.111148 | 0.369336 | 126.088805 | 73.268835 | 2.500000 | 75.768835 | 1 | 1 | 85.768835 |
| Uniform I-III-II | Success | 0.011905 | 0.032862 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |
| Layered Branch I | Success | 0.011734 | 0.011793 | 114.190838 | 71.472348 | 0.000000 | 71.472348 | 0 | 0 | 71.472348 |
| Two entrance classes | Success | 0.011598 | 0.032559 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |
| First-feasible Branch I | Success | 0.011607 | 0.011664 | 114.190838 | 71.472348 | 0.000000 | 71.472348 | 0 | 0 | 71.472348 |
| Without prefixes | Success | 0.011721 | 0.030609 | 116.495240 | 63.375336 | 0.000000 | 63.375336 | 0 | 0 | 63.375336 |

### Case #61

[Scene input](benchmark/case_061.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.127650 | 0.256592 | 135.073941 | 67.274462 | 2.500000 | 69.774462 | 1 | 1 | 79.774462 |
| `HA*` | Success | 0.012714 | 0.012767 | 126.007067 | 64.719308 | 29.526587 | 94.245895 | 4 | 1 | 134.245895 |
| `CC-A*` | Success (incumbent) | 0.177888 | 0.428428 | 160.873675 | 115.033318 | 2.500000 | 117.533318 | 1 | 1 | 127.533318 |
| `BIAGT` | Success | 0.006291 | 0.006342 | 126.007067 | 64.719308 | 29.526587 | 94.245895 | 4 | 1 | 134.245895 |
| `RRT*-Connect` | Success | 0.007498 | 0.752024 | 170.222708 | 118.492861 | 59.553173 | 178.046034 | 10 | 2 | 278.046034 |
| `BiRRT-HC` | Success | 0.011455 | 0.822568 | 200.088589 | 127.270399 | 12.008862 | 139.279261 | 2 | 2 | 159.279261 |
| `CC-PRM` | Success | 0.011398 | 0.512086 | 133.250146 | 85.327602 | 2.500000 | 87.827602 | 1 | 1 | 97.827602 |
| `HA*+CG` | Success | 0.014062 | 1.099267 | 126.066190 | 67.223028 | 19.517724 | 86.740753 | 2 | 1 | 106.740753 |
| `HA*+LIOM` | Success | 0.012809 | 3.119253 | 127.233068 | 61.283630 | 9.360360 | 70.643990 | 1 | 1 | 80.643990 |
| `C-MINLP` | Success | 0.025343 | 3.614375 | 156.029445 | 68.065543 | 20.017724 | 88.083267 | 3 | 1 | 118.083267 |
| Uniform I-II-III | Success | 0.040042 | 0.047224 | 187.520741 | 104.162374 | 0.000000 | 104.162374 | 0 | 0 | 104.162374 |
| Branch I only | Success | 0.037853 | 0.045121 | 187.520741 | 104.162374 | 0.000000 | 104.162374 | 0 | 0 | 104.162374 |
| Branch II only | Success | 0.149218 | 0.315049 | 135.073941 | 67.274462 | 2.500000 | 69.774462 | 1 | 1 | 79.774462 |
| Branch III only | Success | 0.138420 | 0.424428 | 135.347876 | 79.761095 | 2.500000 | 82.261095 | 1 | 1 | 92.261095 |
| Uniform I-III-II | Success | 0.037161 | 0.044344 | 187.520741 | 104.162374 | 0.000000 | 104.162374 | 0 | 0 | 104.162374 |
| Layered Branch I | Success | 0.127990 | 0.256700 | 135.073941 | 67.274462 | 2.500000 | 69.774462 | 1 | 1 | 79.774462 |
| Two entrance classes | Success | 0.136863 | 0.269659 | 135.073941 | 67.274462 | 2.500000 | 69.774462 | 1 | 1 | 79.774462 |
| First-feasible Branch I | Success | 0.136399 | 0.271748 | 135.073941 | 67.274462 | 2.500000 | 69.774462 | 1 | 1 | 79.774462 |
| Without prefixes | Success | 0.132759 | 0.267393 | 135.073941 | 67.274462 | 2.500000 | 69.774462 | 1 | 1 | 79.774462 |

### Case #62

[Scene input](benchmark/case_062.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006481 | 0.013825 | 80.146653 | 45.817437 | 0.000000 | 45.817437 | 0 | 0 | 45.817437 |
| `HA*` | Success | 0.012566 | 0.012629 | 80.084619 | 51.856289 | 20.017724 | 71.874014 | 3 | 0 | 101.874014 |
| `CC-A*` | Success | 0.014055 | 0.182581 | 80.167771 | 43.512611 | 0.000000 | 43.512611 | 0 | 0 | 43.512611 |
| `BIAGT` | Success | 0.005628 | 0.005679 | 80.084619 | 51.856289 | 20.017724 | 71.874014 | 3 | 0 | 101.874014 |
| `RRT*-Connect` | Success | 0.005402 | 0.860054 | 80.084619 | 51.856289 | 20.017724 | 71.874014 | 3 | 0 | 101.874014 |
| `BiRRT-HC` | Success | 0.005478 | 1.013398 | 80.106408 | 56.548080 | 0.000000 | 56.548080 | 0 | 0 | 56.548080 |
| `CC-PRM` | Success | 0.005415 | 0.507681 | 80.125660 | 47.937691 | 0.000000 | 47.937691 | 0 | 0 | 47.937691 |
| `HA*+CG` | Success | 0.012790 | 0.777048 | 80.138419 | 55.813752 | 10.008862 | 65.822614 | 1 | 0 | 75.822614 |
| `HA*+LIOM` | Success | 0.012694 | 2.498032 | 80.108726 | 44.511354 | 3.452010 | 47.963364 | 0 | 0 | 47.963364 |
| `C-MINLP` | Success | 0.005410 | 2.173000 | 80.163182 | 43.510220 | 0.000000 | 43.510220 | 0 | 0 | 43.510220 |
| Uniform I-II-III | Success | 0.006285 | 0.013787 | 80.146653 | 45.817437 | 0.000000 | 45.817437 | 0 | 0 | 45.817437 |
| Branch I only | Success | 0.006282 | 0.013692 | 80.146653 | 45.817437 | 0.000000 | 45.817437 | 0 | 0 | 45.817437 |
| Branch II only | Search exhausted | — | 5.686536 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.023029 | 0.157223 | 83.234304 | 64.121752 | 2.500000 | 66.621752 | 1 | 1 | 76.621752 |
| Uniform I-III-II | Success | 0.006253 | 0.013972 | 80.146653 | 45.817437 | 0.000000 | 45.817437 | 0 | 0 | 45.817437 |
| Layered Branch I | Success | 0.006437 | 0.006503 | 80.124824 | 50.965917 | 0.000000 | 50.965917 | 0 | 0 | 50.965917 |
| Two entrance classes | Success | 0.006568 | 0.013980 | 80.146653 | 45.817437 | 0.000000 | 45.817437 | 0 | 0 | 45.817437 |
| First-feasible Branch I | Success | 0.006232 | 0.006297 | 80.124824 | 50.965917 | 0.000000 | 50.965917 | 0 | 0 | 50.965917 |
| Without prefixes | Success | 0.006124 | 0.013690 | 80.146653 | 45.817437 | 0.000000 | 45.817437 | 0 | 0 | 45.817437 |

### Case #63

[Scene input](benchmark/case_063.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006317 | 0.012806 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |
| `HA*` | Success | 0.015353 | 0.015421 | 45.690751 | 36.036978 | 20.017724 | 56.054703 | 3 | 0 | 86.054703 |
| `CC-A*` | Success (incumbent) | 0.014960 | 0.265256 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |
| `BIAGT` | Success | 0.006069 | 0.006125 | 45.690751 | 36.036978 | 20.017724 | 56.054703 | 3 | 0 | 86.054703 |
| `RRT*-Connect` | Success | 0.005031 | 1.007430 | 45.690751 | 36.036978 | 20.017724 | 56.054703 | 3 | 0 | 86.054703 |
| `BiRRT-HC` | Success | 0.005142 | 1.006409 | 45.798445 | 45.117648 | 0.000000 | 45.117648 | 0 | 0 | 45.117648 |
| `CC-PRM` | Success | 0.005860 | 0.507921 | 45.911920 | 37.624263 | 0.000000 | 37.624263 | 0 | 0 | 37.624263 |
| `HA*+CG` | Success | 0.013662 | 0.552810 | 45.695374 | 37.148758 | 10.008862 | 47.157620 | 1 | 0 | 57.157620 |
| `HA*+LIOM` | Success | 0.014282 | 1.652182 | 45.751211 | 28.671259 | 4.807555 | 33.478815 | 0 | 0 | 33.478815 |
| `C-MINLP` | Success | 0.006731 | 0.315927 | 46.245232 | 26.551283 | 0.554375 | 27.105658 | 0 | 0 | 27.105658 |
| Uniform I-II-III | Success | 0.005769 | 0.012335 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |
| Branch I only | Success | 0.006877 | 0.013605 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |
| Branch II only | Search exhausted | — | 6.300528 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.012820 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.005988 | 0.012605 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |
| Layered Branch I | Success | 0.005932 | 0.005982 | 45.911734 | 37.661243 | 0.000000 | 37.661243 | 0 | 0 | 37.661243 |
| Two entrance classes | Success | 0.005884 | 0.012536 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |
| First-feasible Branch I | Success | 0.006149 | 0.006273 | 45.911734 | 37.661243 | 0.000000 | 37.661243 | 0 | 0 | 37.661243 |
| Without prefixes | Success | 0.005884 | 0.012429 | 46.173237 | 28.320933 | 0.000000 | 28.320933 | 0 | 0 | 28.320933 |

### Case #64

[Scene input](benchmark/case_064.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.009836 | 0.016803 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |
| `HA*` | Success | 0.013939 | 0.014002 | 149.042270 | 71.217644 | 29.526587 | 100.744230 | 4 | 1 | 140.744230 |
| `CC-A*` | Success (incumbent) | 0.015883 | 0.266235 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |
| `BIAGT` | Success | 0.008354 | 0.008411 | 149.217783 | 77.099391 | 29.526587 | 106.625978 | 5 | 1 | 156.625978 |
| `RRT*-Connect` | Success | 0.008314 | 0.712541 | 148.998306 | 89.129225 | 29.526587 | 118.655812 | 4 | 1 | 158.655812 |
| `BiRRT-HC` | Success | 0.007212 | 0.943681 | 150.375074 | 96.483784 | 9.508862 | 105.992646 | 1 | 1 | 115.992646 |
| `CC-PRM` | Success | 0.008053 | 0.508534 | 152.979984 | 95.848945 | 2.500000 | 98.348945 | 1 | 1 | 108.348945 |
| `HA*+CG` | Success | 0.013861 | 0.387211 | 149.049745 | 72.552797 | 19.517724 | 92.070521 | 2 | 1 | 112.070521 |
| `HA*+LIOM` | Success | 0.014844 | 3.741677 | 150.140120 | 66.737220 | 11.437128 | 78.174348 | 1 | 1 | 88.174348 |
| `C-MINLP` | Success | 0.009089 | 9.500754 | 175.694414 | 73.497072 | 25.203071 | 98.700143 | 4 | 1 | 138.700143 |
| Uniform I-II-III | Success | 0.009039 | 0.016035 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |
| Branch I only | Success | 0.010044 | 0.017024 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |
| Branch II only | Success | 0.241088 | 0.527236 | 158.112841 | 73.883031 | 2.500000 | 76.383031 | 1 | 1 | 86.383031 |
| Branch III only | Success | 0.079259 | 0.247254 | 159.091698 | 87.588253 | 2.500000 | 90.088253 | 1 | 1 | 100.088253 |
| Uniform I-III-II | Success | 0.008894 | 0.016425 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |
| Layered Branch I | Success | 0.008824 | 0.008886 | 180.658572 | 103.856536 | 0.000000 | 103.856536 | 0 | 0 | 103.856536 |
| Two entrance classes | Success | 0.008809 | 0.016681 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |
| First-feasible Branch I | Success | 0.008960 | 0.009046 | 180.658572 | 103.856536 | 0.000000 | 103.856536 | 0 | 0 | 103.856536 |
| Without prefixes | Success | 0.009030 | 0.016027 | 184.668296 | 97.278977 | 0.000000 | 97.278977 | 0 | 0 | 97.278977 |

### Case #65

[Scene input](benchmark/case_065.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.132896 | 0.267334 | 141.635079 | 68.370368 | 2.500000 | 70.870368 | 1 | 1 | 80.870368 |
| `HA*` | Success | 0.012736 | 0.012815 | 132.604923 | 66.130888 | 29.526587 | 95.657475 | 4 | 1 | 135.657475 |
| `CC-A*` | Success (incumbent) | 0.041112 | 0.291566 | 158.127825 | 112.259221 | 2.500000 | 114.759221 | 1 | 1 | 124.759221 |
| `BIAGT` | Success | 0.009026 | 0.009107 | 132.604923 | 66.130888 | 29.526587 | 95.657475 | 4 | 1 | 135.657475 |
| `RRT*-Connect` | Success | 0.008459 | 0.598576 | 132.970873 | 84.161753 | 49.544311 | 133.706064 | 8 | 1 | 213.706064 |
| `BiRRT-HC` | Success | 0.008927 | 0.835226 | 134.137531 | 89.759858 | 9.508862 | 99.268720 | 1 | 1 | 109.268720 |
| `CC-PRM` | Success | 0.022907 | 0.527292 | 138.305234 | 101.310061 | 2.500000 | 103.810061 | 1 | 1 | 113.810061 |
| `HA*+CG` | Success | 0.013625 | 1.321785 | 132.666728 | 68.382822 | 19.517724 | 87.900546 | 2 | 1 | 107.900546 |
| `HA*+LIOM` | Success | 0.012955 | 3.468820 | 134.301967 | 62.178784 | 8.523310 | 70.702094 | 1 | 1 | 80.702094 |
| `C-MINLP` | Success | 0.014493 | 4.277982 | 154.097674 | 68.373401 | 25.203071 | 93.576471 | 4 | 1 | 133.576471 |
| Uniform I-II-III | Success | 0.056392 | 0.064732 | 199.973854 | 115.730070 | 0.000000 | 115.730070 | 0 | 0 | 115.730070 |
| Branch I only | Success | 0.057700 | 0.066124 | 199.973854 | 115.730070 | 0.000000 | 115.730070 | 0 | 0 | 115.730070 |
| Branch II only | Success | 0.152127 | 0.286464 | 141.635079 | 68.370368 | 2.500000 | 70.870368 | 1 | 1 | 80.870368 |
| Branch III only | Success | 0.069739 | 0.206338 | 142.000398 | 82.420996 | 2.500000 | 84.920996 | 1 | 1 | 94.920996 |
| Uniform I-III-II | Success | 0.055744 | 0.064416 | 199.973854 | 115.730070 | 0.000000 | 115.730070 | 0 | 0 | 115.730070 |
| Layered Branch I | Success | 0.146699 | 0.287998 | 141.635079 | 68.370368 | 2.500000 | 70.870368 | 1 | 1 | 80.870368 |
| Two entrance classes | Success | 0.133102 | 0.263092 | 141.635079 | 68.370368 | 2.500000 | 70.870368 | 1 | 1 | 80.870368 |
| First-feasible Branch I | Success | 0.134129 | 0.266847 | 141.635079 | 68.370368 | 2.500000 | 70.870368 | 1 | 1 | 80.870368 |
| Without prefixes | Success | 0.130728 | 0.261633 | 141.635079 | 68.370368 | 2.500000 | 70.870368 | 1 | 1 | 80.870368 |

### Case #66

[Scene input](benchmark/case_066.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.328945 | 0.483906 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |
| `HA*` | Success | 0.015739 | 0.015809 | 69.942159 | 48.652378 | 29.526587 | 78.178964 | 4 | 1 | 118.178964 |
| `CC-A*` | Success (incumbent) | 0.052194 | 0.302603 | 76.266503 | 74.407931 | 2.500000 | 76.907931 | 1 | 1 | 86.907931 |
| `BIAGT` | Success | 0.008106 | 0.008154 | 69.942159 | 48.652378 | 29.526587 | 78.178964 | 4 | 1 | 118.178964 |
| `RRT*-Connect` | Success | 0.006922 | 1.018929 | 67.030473 | 50.357479 | 29.526587 | 79.884065 | 4 | 1 | 119.884065 |
| `BiRRT-HC` | Success | 0.008684 | 1.026639 | 67.441141 | 60.217884 | 9.508862 | 69.726746 | 1 | 1 | 79.726746 |
| `CC-PRM` | Success | 0.007388 | 0.508318 | 71.805310 | 59.102894 | 2.500000 | 61.602894 | 1 | 1 | 71.602894 |
| `HA*+CG` | Success | 0.015608 | 0.885031 | 69.944286 | 48.804721 | 19.517724 | 68.322445 | 2 | 1 | 88.322445 |
| `HA*+LIOM` | Success | 0.018839 | 2.453267 | 72.157434 | 40.818955 | 12.144681 | 52.963635 | 1 | 1 | 62.963635 |
| `C-MINLP` | Success | 0.046097 | 0.747647 | 87.770334 | 51.113385 | 25.203071 | 76.316456 | 4 | 1 | 116.316456 |
| Uniform I-II-III | Success | 0.360315 | 0.525969 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |
| Branch I only | Search exhausted | — | 0.012858 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.389221 | 0.592372 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |
| Branch III only | Success | 0.259807 | 0.643686 | 80.531045 | 53.665810 | 2.500000 | 56.165810 | 1 | 1 | 66.165810 |
| Uniform I-III-II | Success | 0.194581 | 0.369633 | 80.531045 | 53.665810 | 2.500000 | 56.165810 | 1 | 1 | 66.165810 |
| Layered Branch I | Success | 0.332216 | 0.486972 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |
| Two entrance classes | Success | 0.333703 | 0.491136 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |
| First-feasible Branch I | Success | 0.355468 | 0.518332 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |
| Without prefixes | Success | 0.349651 | 0.514959 | 88.286807 | 51.628619 | 2.500000 | 54.128619 | 1 | 1 | 64.128619 |

### Case #67

[Scene input](benchmark/case_067.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005319 | 0.010207 | 96.075178 | 54.061649 | 0.000000 | 54.061649 | 0 | 0 | 54.061649 |
| `HA*` | Success | 0.007269 | 0.007323 | 96.034381 | 60.189908 | 20.017724 | 80.207633 | 3 | 0 | 110.207633 |
| `CC-A*` | Success | 0.008944 | 0.133180 | 96.088233 | 51.472855 | 0.000000 | 51.472855 | 0 | 0 | 51.472855 |
| `BIAGT` | Success | 0.003269 | 0.003310 | 96.034381 | 60.189908 | 20.017724 | 80.207633 | 3 | 0 | 110.207633 |
| `RRT*-Connect` | Success | 0.006124 | 0.488204 | 96.034381 | 60.189908 | 20.017724 | 80.207633 | 3 | 0 | 110.207633 |
| `BiRRT-HC` | Success | 0.003448 | 0.675994 | 96.050365 | 66.865958 | 0.000000 | 66.865958 | 0 | 0 | 66.865958 |
| `CC-PRM` | Success | 0.004304 | 0.504557 | 96.064466 | 57.751635 | 0.000000 | 57.751635 | 0 | 0 | 57.751635 |
| `HA*+CG` | Success | 0.008935 | 0.740301 | 96.036683 | 65.983319 | 10.008862 | 75.992181 | 1 | 0 | 85.992181 |
| `HA*+LIOM` | Success | 0.007388 | 2.707369 | 96.056545 | 52.986941 | 3.405638 | 56.392579 | 0 | 0 | 56.392579 |
| `C-MINLP` | Success | 0.003842 | 2.678649 | 96.087929 | 51.472596 | 0.500002 | 51.972598 | 0 | 0 | 51.972598 |
| Uniform I-II-III | Success | 0.004292 | 0.009268 | 96.075178 | 54.061649 | 0.000000 | 54.061649 | 0 | 0 | 54.061649 |
| Branch I only | Success | 0.004676 | 0.011458 | 96.075178 | 54.061649 | 0.000000 | 54.061649 | 0 | 0 | 54.061649 |
| Branch II only | Success | 0.136595 | 0.387289 | 177.096669 | 87.399262 | 2.500000 | 89.899262 | 1 | 1 | 99.899262 |
| Branch III only | Success | 0.080488 | 0.243606 | 111.969417 | 67.325767 | 2.500000 | 69.825767 | 1 | 1 | 79.825767 |
| Uniform I-III-II | Success | 0.004372 | 0.009347 | 96.075178 | 54.061649 | 0.000000 | 54.061649 | 0 | 0 | 54.061649 |
| Layered Branch I | Success | 0.004116 | 0.004152 | 96.062402 | 59.432425 | 0.000000 | 59.432425 | 0 | 0 | 59.432425 |
| Two entrance classes | Success | 0.004099 | 0.009042 | 96.075178 | 54.061649 | 0.000000 | 54.061649 | 0 | 0 | 54.061649 |
| First-feasible Branch I | Success | 0.004249 | 0.004290 | 96.062402 | 59.432425 | 0.000000 | 59.432425 | 0 | 0 | 59.432425 |
| Without prefixes | Success | 0.004237 | 0.009267 | 96.075178 | 54.061649 | 0.000000 | 54.061649 | 0 | 0 | 54.061649 |

### Case #68

[Scene input](benchmark/case_068.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006381 | 0.014346 | 111.393557 | 62.391929 | 0.000000 | 62.391929 | 0 | 0 | 62.391929 |
| `HA*` | Success | 0.011982 | 0.012059 | 111.217682 | 68.837191 | 20.017724 | 88.854915 | 3 | 0 | 118.854915 |
| `CC-A*` | Success | 0.012784 | 0.199304 | 111.454208 | 59.155843 | 0.000000 | 59.155843 | 0 | 0 | 59.155843 |
| `BIAGT` | Success | 0.005856 | 0.005914 | 111.217682 | 68.837191 | 20.017724 | 88.854915 | 3 | 0 | 118.854915 |
| `RRT*-Connect` | Success | 0.007135 | 0.686264 | 111.217682 | 68.837191 | 20.017724 | 88.854915 | 3 | 0 | 118.854915 |
| `BiRRT-HC` | Success | 0.005734 | 0.872493 | 111.274243 | 77.651732 | 0.000000 | 77.651732 | 0 | 0 | 77.651732 |
| `CC-PRM` | Success | 0.005703 | 0.506286 | 111.325551 | 69.684194 | 0.000000 | 69.684194 | 0 | 0 | 69.684194 |
| `HA*+CG` | Success | 0.012511 | 0.517134 | 111.231529 | 68.433906 | 10.008862 | 78.442769 | 1 | 0 | 88.442769 |
| `HA*+LIOM` | Success | 0.012226 | 3.630940 | 111.344483 | 61.029541 | 4.486013 | 65.515554 | 0 | 0 | 65.515554 |
| `C-MINLP` | Success | 0.005619 | 2.806488 | 111.217682 | 68.837174 | 20.017724 | 88.854899 | 3 | 0 | 118.854899 |
| Uniform I-II-III | Success | 0.006422 | 0.014436 | 111.393557 | 62.391929 | 0.000000 | 62.391929 | 0 | 0 | 62.391929 |
| Branch I only | Success | 0.006785 | 0.015296 | 111.393557 | 62.391929 | 0.000000 | 62.391929 | 0 | 0 | 62.391929 |
| Branch II only | Search exhausted | — | 3.357520 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.051932 | 0.169758 | 127.116356 | 76.173757 | 2.500000 | 78.673757 | 1 | 1 | 88.673757 |
| Uniform I-III-II | Success | 0.006433 | 0.014577 | 111.393557 | 62.391929 | 0.000000 | 62.391929 | 0 | 0 | 62.391929 |
| Layered Branch I | Success | 0.006775 | 0.006843 | 111.325518 | 69.688723 | 0.000000 | 69.688723 | 0 | 0 | 69.688723 |
| Two entrance classes | Success | 0.006524 | 0.014579 | 111.393557 | 62.391929 | 0.000000 | 62.391929 | 0 | 0 | 62.391929 |
| First-feasible Branch I | Success | 0.006422 | 0.006483 | 111.325518 | 69.688723 | 0.000000 | 69.688723 | 0 | 0 | 69.688723 |
| Without prefixes | Success | 0.006456 | 0.014574 | 111.393557 | 62.391929 | 0.000000 | 62.391929 | 0 | 0 | 62.391929 |

### Case #69

[Scene input](benchmark/case_069.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.008280 | 0.020043 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| `HA*` | Success | 0.014829 | 0.014916 | 131.957951 | 79.182975 | 20.017724 | 99.200699 | 3 | 0 | 129.200699 |
| `CC-A*` | Success (incumbent) | 0.018021 | 0.268299 | 132.179892 | 69.518618 | 0.000000 | 69.518618 | 0 | 0 | 69.518618 |
| `BIAGT` | Success | 0.008386 | 0.008455 | 131.957951 | 79.182975 | 20.017724 | 99.200699 | 3 | 0 | 129.200699 |
| `RRT*-Connect` | Success | 0.007592 | 0.816470 | 131.957951 | 79.182975 | 20.017724 | 99.200699 | 3 | 0 | 129.200699 |
| `BiRRT-HC` | Success | 0.008580 | 0.928762 | 132.012223 | 87.953869 | 0.000000 | 87.953869 | 0 | 0 | 87.953869 |
| `CC-PRM` | Success | 0.007745 | 0.508704 | 132.060982 | 79.934483 | 0.000000 | 79.934483 | 0 | 0 | 79.934483 |
| `HA*+CG` | Success | 0.014934 | 0.459356 | 132.018903 | 77.728879 | 10.008862 | 87.737741 | 1 | 0 | 97.737741 |
| `HA*+LIOM` | Success | 0.015002 | 3.735380 | 132.071320 | 71.129243 | 4.775657 | 75.904900 | 0 | 0 | 75.904900 |
| `C-MINLP` | Success | 0.007524 | 3.487935 | 132.165038 | 69.511148 | 0.000000 | 69.511148 | 0 | 0 | 69.511148 |
| Uniform I-II-III | Success | 0.008149 | 0.019905 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| Branch I only | Success | 0.008619 | 0.020466 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| Branch II only | Search exhausted | — | 1.013053 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.038920 | 0.237048 | 147.859103 | 86.522089 | 2.500000 | 89.022089 | 1 | 1 | 99.022089 |
| Uniform I-III-II | Success | 0.008189 | 0.020202 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| Layered Branch I | Success | 0.008173 | 0.008231 | 132.060891 | 79.947870 | 0.000000 | 79.947870 | 0 | 0 | 79.947870 |
| Two entrance classes | Success | 0.008415 | 0.020256 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |
| First-feasible Branch I | Success | 0.008258 | 0.008315 | 132.060891 | 79.947870 | 0.000000 | 79.947870 | 0 | 0 | 79.947870 |
| Without prefixes | Success | 0.008302 | 0.020045 | 132.123491 | 72.752081 | 0.000000 | 72.752081 | 0 | 0 | 72.752081 |

### Case #70

[Scene input](benchmark/case_070.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.009327 | 0.014008 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |
| `HA*` | Success | 0.007935 | 0.007988 | 113.142962 | 69.634212 | 29.526587 | 99.160798 | 4 | 1 | 139.160798 |
| `CC-A*` | Success (incumbent) | 0.009759 | 0.260200 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |
| `BIAGT` | Success | 0.003829 | 0.003868 | 113.142962 | 69.634212 | 29.526587 | 99.160798 | 4 | 1 | 139.160798 |
| `RRT*-Connect` | Success | 0.004882 | 0.561769 | 113.116796 | 70.772290 | 29.526587 | 100.298877 | 4 | 1 | 140.298877 |
| `BiRRT-HC` | Success | 0.003879 | 0.592867 | 113.137884 | 78.608376 | 9.508862 | 88.117238 | 1 | 1 | 98.117238 |
| `CC-PRM` | Success | 0.004408 | 0.505782 | 117.076309 | 76.592563 | 2.500000 | 79.092563 | 1 | 1 | 89.092563 |
| `HA*+CG` | Success | 0.008023 | 1.219073 | 113.148376 | 76.147811 | 19.517724 | 95.665535 | 2 | 1 | 115.665535 |
| `HA*+LIOM` | Success | 0.008396 | 3.262355 | 113.258700 | 63.597752 | 14.381034 | 77.978786 | 1 | 1 | 87.978786 |
| `C-MINLP` | Success | 0.006088 | 3.329643 | 145.727124 | 77.213356 | 2.735929 | 79.949284 | 0 | 0 | 79.949284 |
| Uniform I-II-III | Success | 0.005671 | 0.010172 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |
| Branch I only | Success | 0.005645 | 0.010071 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |
| Branch II only | Success | 0.114641 | 0.200713 | 122.265828 | 66.368447 | 2.500000 | 68.868447 | 1 | 1 | 78.868447 |
| Branch III only | Success | 0.119998 | 0.306929 | 126.008632 | 69.653168 | 2.500000 | 72.153168 | 1 | 1 | 82.153168 |
| Uniform I-III-II | Success | 0.005681 | 0.010142 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |
| Layered Branch I | Success | 0.005731 | 0.005774 | 147.460604 | 88.871333 | 0.000000 | 88.871333 | 0 | 0 | 88.871333 |
| Two entrance classes | Success | 0.005555 | 0.009937 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |
| First-feasible Branch I | Success | 0.005648 | 0.005691 | 147.460604 | 88.871333 | 0.000000 | 88.871333 | 0 | 0 | 88.871333 |
| Without prefixes | Success | 0.005708 | 0.010095 | 151.495549 | 80.937408 | 0.000000 | 80.937408 | 0 | 0 | 80.937408 |

### Case #71

[Scene input](benchmark/case_071.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007790 | 0.015616 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |
| `HA*` | Success | 0.011653 | 0.011715 | 130.972309 | 70.725691 | 29.526587 | 100.252277 | 4 | 1 | 140.252277 |
| `CC-A*` | Success (incumbent) | 0.011596 | 0.261948 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |
| `BIAGT` | Success | 0.005250 | 0.005307 | 108.085764 | 65.622735 | 20.017724 | 85.640459 | 3 | 0 | 115.640459 |
| `RRT*-Connect` | Success | 0.005242 | 0.657368 | 108.081723 | 66.538187 | 29.526587 | 96.064774 | 4 | 1 | 136.064774 |
| `BiRRT-HC` | Success | 0.006231 | 0.730653 | 109.101822 | 70.860913 | 0.000000 | 70.860913 | 0 | 0 | 70.860913 |
| `CC-PRM` | Success | 0.005582 | 0.506053 | 110.111526 | 64.681973 | 0.000000 | 64.681973 | 0 | 0 | 64.681973 |
| `HA*+CG` | Success | 0.012482 | 0.686082 | 130.974340 | 72.156286 | 19.517724 | 91.674010 | 2 | 1 | 111.674010 |
| `HA*+LIOM` | Success | 0.011629 | 3.560665 | 132.812894 | 64.584480 | 11.227561 | 75.812040 | 1 | 1 | 85.812040 |
| `C-MINLP` | Success | 0.007360 | 2.613172 | 111.831736 | 59.344572 | 0.823473 | 60.168045 | 0 | 0 | 60.168045 |
| Uniform I-II-III | Success | 0.006215 | 0.014068 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |
| Branch I only | Success | 0.006441 | 0.015034 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |
| Branch II only | Success | 0.241719 | 0.468548 | 146.633217 | 75.600463 | 2.500000 | 78.100463 | 1 | 1 | 88.100463 |
| Branch III only | Success | 0.025539 | 0.127723 | 121.480874 | 71.682211 | 2.500000 | 74.182211 | 1 | 1 | 84.182211 |
| Uniform I-III-II | Success | 0.006516 | 0.014503 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |
| Layered Branch I | Success | 0.006593 | 0.006656 | 110.110944 | 67.414107 | 0.000000 | 67.414107 | 0 | 0 | 67.414107 |
| Two entrance classes | Success | 0.006263 | 0.014073 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |
| First-feasible Branch I | Success | 0.006146 | 0.006204 | 110.110944 | 67.414107 | 0.000000 | 67.414107 | 0 | 0 | 67.414107 |
| Without prefixes | Success | 0.006161 | 0.014099 | 112.114190 | 60.903289 | 0.000000 | 60.903289 | 0 | 0 | 60.903289 |

### Case #72

[Scene input](benchmark/case_072.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.096118 | 0.138537 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| `HA*` | Success | 0.012016 | 0.012084 | 111.300336 | 69.133435 | 29.526587 | 98.660021 | 4 | 1 | 138.660021 |
| `CC-A*` | Timeout | — | 9.817346 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.006036 | 0.006084 | 111.300336 | 69.133435 | 29.526587 | 98.660021 | 4 | 1 | 138.660021 |
| `RRT*-Connect` | Success | 0.009984 | 0.842481 | 179.338818 | 130.088160 | 78.570898 | 208.659058 | 12 | 4 | 328.659058 |
| `BiRRT-HC` | Success | 0.015610 | 0.810245 | 175.321407 | 122.963072 | 33.531018 | 156.494090 | 4 | 4 | 196.494090 |
| `CC-PRM` | Success | 0.031119 | 0.531430 | 116.001826 | 86.278601 | 2.500000 | 88.778601 | 1 | 1 | 98.778601 |
| `HA*+CG` | Success | 0.011813 | 1.222231 | 111.459159 | 69.049442 | 19.517724 | 88.567166 | 2 | 1 | 108.567166 |
| `HA*+LIOM` | Success | 0.011520 | 3.487569 | 111.349427 | 63.712997 | 14.460765 | 78.173763 | 1 | 1 | 88.173763 |
| `C-MINLP` | Success | 4.656567 | 8.417900 | 143.107711 | 63.121627 | 13.110700 | 76.232327 | 3 | 3 | 106.232327 |
| Uniform I-II-III | Success | 0.357347 | 0.403716 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| Branch I only | Branch-I budget | — | 0.253343 | — | — | — | — | — | — | — |
| Branch II only | Success | 1.349423 | 1.437479 | 120.013546 | 83.234389 | 2.500000 | 85.734389 | 1 | 1 | 95.734389 |
| Branch III only | Success | 0.055782 | 0.101895 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| Uniform I-III-II | Success | 0.309008 | 0.354810 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| Layered Branch I | Success | 0.102772 | 0.149728 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| Two entrance classes | Success | 0.101525 | 0.146734 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| First-feasible Branch I | Success | 0.098497 | 0.141702 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |
| Without prefixes | Success | 0.098966 | 0.142691 | 119.988019 | 69.161199 | 2.500000 | 71.661199 | 1 | 1 | 81.661199 |

### Case #73

[Scene input](benchmark/case_073.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.199366 | 0.473163 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |
| `HA*` | Success | 0.023502 | 0.023574 | 116.822276 | 74.479973 | 29.526587 | 104.006559 | 5 | 1 | 154.006559 |
| `CC-A*` | Success (incumbent) | 2.166355 | 2.418001 | 177.275014 | 126.225801 | 2.500000 | 128.725801 | 1 | 1 | 138.725801 |
| `BIAGT` | Success | 0.017873 | 0.017925 | 116.669616 | 69.434407 | 29.526587 | 98.960994 | 5 | 1 | 148.960994 |
| `RRT*-Connect` | Success | 0.024252 | 1.026396 | 141.188251 | 100.106017 | 68.062035 | 168.168052 | 9 | 3 | 258.168052 |
| `BiRRT-HC` | Success | 0.029973 | 1.040097 | 128.670859 | 95.303553 | 12.008862 | 107.312415 | 2 | 2 | 127.312415 |
| `CC-PRM` | Success | 0.148347 | 0.652062 | 169.045785 | 127.650060 | 5.000000 | 132.650060 | 2 | 2 | 152.650060 |
| `HA*+CG` | Success | 0.023614 | 3.023889 | 116.822276 | 74.479973 | 29.526587 | 104.006559 | 5 | 1 | 154.006559 |
| `HA*+LIOM` | Success | 0.024012 | 4.058480 | 116.890094 | 64.742395 | 9.973385 | 74.715779 | 1 | 1 | 84.715779 |
| `C-MINLP` | Success | 0.621348 | 4.038524 | 116.951320 | 68.049308 | 30.026587 | 98.075894 | 5 | 1 | 148.075894 |
| Uniform I-II-III | Success | 0.463247 | 0.749995 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |
| Branch I only | Branch-I budget | — | 0.253849 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.199405 | 0.473371 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |
| Branch III only | Success | 0.082963 | 0.208591 | 124.740385 | 73.610449 | 2.500000 | 76.110449 | 1 | 1 | 86.110449 |
| Uniform I-III-II | Success | 0.341827 | 0.430985 | 124.740385 | 73.610449 | 2.500000 | 76.110449 | 1 | 1 | 86.110449 |
| Layered Branch I | Success | 0.204598 | 0.490768 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |
| Two entrance classes | Success | 0.199120 | 0.471233 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |
| First-feasible Branch I | Success | 0.195170 | 0.466585 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |
| Without prefixes | Success | 0.206862 | 0.486481 | 126.315131 | 66.321111 | 2.500000 | 68.821111 | 1 | 1 | 78.821111 |

### Case #74

[Scene input](benchmark/case_074.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006104 | 0.006151 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| `HA*` | Success | 0.015496 | 0.015547 | 47.397155 | 37.413405 | 20.017724 | 57.431129 | 3 | 0 | 87.431129 |
| `CC-A*` | Success (incumbent) | 0.014681 | 0.264979 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| `BIAGT` | Success | 0.006922 | 0.006965 | 47.397155 | 37.413405 | 20.017724 | 57.431129 | 3 | 0 | 87.431129 |
| `RRT*-Connect` | Success | 0.005297 | 1.006392 | 47.397155 | 37.413405 | 20.017724 | 57.431129 | 3 | 0 | 87.431129 |
| `BiRRT-HC` | Success | 0.005544 | 1.017409 | 47.774858 | 47.203814 | 0.000000 | 47.203814 | 0 | 0 | 47.203814 |
| `CC-PRM` | Success | 0.005700 | 0.505920 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| `HA*+CG` | Success | 0.014013 | 0.616068 | 47.400065 | 38.693645 | 10.008862 | 48.702507 | 1 | 0 | 58.702507 |
| `HA*+LIOM` | Success | 0.013879 | 1.582569 | 47.676002 | 32.157591 | 4.689446 | 36.847037 | 0 | 0 | 36.847037 |
| `C-MINLP` | Success | 0.005650 | 0.364023 | 47.810972 | 29.011357 | 3.813226 | 32.824583 | 0 | 0 | 32.824583 |
| Uniform I-II-III | Success | 0.005960 | 0.005999 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| Branch I only | Success | 0.007366 | 0.007426 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| Branch II only | Search exhausted | — | 5.944921 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.012353 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 0.005897 | 0.005939 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| Layered Branch I | Success | 0.005906 | 0.005951 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| Two entrance classes | Success | 0.005870 | 0.005910 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| First-feasible Branch I | Success | 0.005902 | 0.005940 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |
| Without prefixes | Success | 0.006269 | 0.006313 | 48.238036 | 40.027907 | 0.000000 | 40.027907 | 0 | 0 | 40.027907 |

### Case #75

[Scene input](benchmark/case_075.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.124459 | 0.254773 | 138.041665 | 67.946511 | 2.500000 | 70.446511 | 1 | 1 | 80.446511 |
| `HA*` | Success | 0.013471 | 0.013546 | 128.980565 | 65.434046 | 29.526587 | 94.960632 | 4 | 1 | 134.960632 |
| `CC-A*` | Success (incumbent) | 0.042079 | 0.292501 | 157.903675 | 114.440705 | 2.500000 | 116.940705 | 1 | 1 | 126.940705 |
| `BIAGT` | Success | 0.006626 | 0.006687 | 128.980565 | 65.434046 | 29.526587 | 94.960632 | 4 | 1 | 134.960632 |
| `RRT*-Connect` | Success | 0.007110 | 0.704039 | 129.418151 | 83.303277 | 39.535449 | 122.838726 | 6 | 1 | 182.838726 |
| `BiRRT-HC` | Success | 0.018959 | 0.691018 | 189.105980 | 149.719584 | 17.008862 | 166.728446 | 4 | 4 | 206.728446 |
| `CC-PRM` | Success | 0.018907 | 0.519217 | 139.391159 | 93.701452 | 2.500000 | 96.201452 | 1 | 1 | 106.201452 |
| `HA*+CG` | Success | 0.013206 | 1.304062 | 129.039701 | 68.656242 | 19.517724 | 88.173966 | 2 | 1 | 108.173966 |
| `HA*+LIOM` | Success | 0.014811 | 3.748209 | 129.547607 | 60.998053 | 11.629563 | 72.627616 | 1 | 1 | 82.627616 |
| `C-MINLP` | Success | 0.032513 | 3.612593 | 158.882091 | 68.699438 | 20.017724 | 88.717162 | 3 | 1 | 118.717162 |
| Uniform I-II-III | Success | 0.058175 | 0.058596 | 192.224441 | 116.418766 | 0.000000 | 116.418766 | 0 | 0 | 116.418766 |
| Branch I only | Success | 0.067771 | 0.068207 | 192.224441 | 116.418766 | 0.000000 | 116.418766 | 0 | 0 | 116.418766 |
| Branch II only | Success | 0.149539 | 0.309345 | 138.041665 | 67.946511 | 2.500000 | 70.446511 | 1 | 1 | 80.446511 |
| Branch III only | Success | 0.087571 | 0.245336 | 139.718990 | 81.239624 | 2.500000 | 83.739624 | 1 | 1 | 93.739624 |
| Uniform I-III-II | Success | 0.062084 | 0.062509 | 192.224441 | 116.418766 | 0.000000 | 116.418766 | 0 | 0 | 116.418766 |
| Layered Branch I | Success | 0.136796 | 0.273245 | 138.041665 | 67.946511 | 2.500000 | 70.446511 | 1 | 1 | 80.446511 |
| Two entrance classes | Success | 0.131856 | 0.268782 | 138.041665 | 67.946511 | 2.500000 | 70.446511 | 1 | 1 | 80.446511 |
| First-feasible Branch I | Success | 0.132374 | 0.270764 | 138.041665 | 67.946511 | 2.500000 | 70.446511 | 1 | 1 | 80.446511 |
| Without prefixes | Success | 0.132058 | 0.269778 | 138.041665 | 67.946511 | 2.500000 | 70.446511 | 1 | 1 | 80.446511 |

### Case #76

[Scene input](benchmark/case_076.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.322117 | 0.464950 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |
| `HA*` | Success | 0.015662 | 0.015714 | 69.907957 | 48.640655 | 29.526587 | 78.167242 | 4 | 1 | 118.167242 |
| `CC-A*` | Success (incumbent) | 0.054236 | 0.304581 | 77.282196 | 59.414901 | 2.500000 | 61.914901 | 1 | 1 | 71.914901 |
| `BIAGT` | Success | 0.006986 | 0.007028 | 69.907957 | 48.640655 | 29.526587 | 78.167242 | 4 | 1 | 118.167242 |
| `RRT*-Connect` | Success | 0.006941 | 1.015701 | 67.000760 | 50.353096 | 29.526587 | 79.879682 | 4 | 1 | 119.879682 |
| `BiRRT-HC` | Success | 0.007237 | 1.014005 | 67.418688 | 60.226590 | 9.508862 | 69.735452 | 1 | 1 | 79.735452 |
| `CC-PRM` | Success | 0.008269 | 0.511414 | 71.790762 | 59.116668 | 2.500000 | 61.616668 | 1 | 1 | 71.616668 |
| `HA*+CG` | Success | 0.015342 | 0.846184 | 69.910511 | 49.760074 | 19.517724 | 69.277798 | 2 | 1 | 89.277798 |
| `HA*+LIOM` | Success | 0.016766 | 2.478135 | 71.185010 | 43.004510 | 12.866034 | 55.870545 | 1 | 1 | 65.870545 |
| `C-MINLP` | Success | 0.042837 | 3.015417 | 91.163094 | 44.884913 | 6.218398 | 51.103310 | 1 | 1 | 61.103310 |
| Uniform I-II-III | Success | 0.351975 | 0.501550 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |
| Branch I only | Search exhausted | — | 0.014643 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.432459 | 0.700125 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |
| Branch III only | Success | 0.305731 | 0.535938 | 80.452242 | 54.371425 | 2.500000 | 56.871425 | 1 | 1 | 66.871425 |
| Uniform I-III-II | Success | 0.175476 | 0.333583 | 80.452242 | 54.371425 | 2.500000 | 56.871425 | 1 | 1 | 66.871425 |
| Layered Branch I | Success | 0.328055 | 0.478823 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |
| Two entrance classes | Success | 0.339921 | 0.489224 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |
| First-feasible Branch I | Success | 0.340105 | 0.489205 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |
| Without prefixes | Success | 0.333884 | 0.484571 | 87.957738 | 51.599753 | 2.500000 | 54.099753 | 1 | 1 | 64.099753 |

### Case #77

[Scene input](benchmark/case_077.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.111734 | 0.131787 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| `HA*` | Success | 0.009875 | 0.009923 | 172.186566 | 94.803758 | 29.526587 | 124.330344 | 4 | 1 | 164.330344 |
| `CC-A*` | Timeout | — | 9.816266 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.009556 | 0.009602 | 177.489910 | 107.142725 | 49.406141 | 156.548866 | 7 | 1 | 226.548866 |
| `RRT*-Connect` | Success | 0.006675 | 0.653413 | 173.616314 | 107.203021 | 49.044311 | 156.247332 | 7 | 2 | 226.247332 |
| `BiRRT-HC` | Success | 0.010350 | 0.774745 | 205.138830 | 140.311518 | 28.526587 | 168.838104 | 3 | 3 | 198.838104 |
| `CC-PRM` | Success | 0.035182 | 0.535709 | 180.069072 | 106.825334 | 2.500000 | 109.325334 | 1 | 1 | 119.325334 |
| `HA*+CG` | Success | 0.010233 | 1.851046 | 172.201473 | 96.538904 | 19.517724 | 116.056628 | 2 | 1 | 136.056628 |
| `HA*+LIOM` | Success | 0.010047 | 4.694609 | 172.246301 | 88.782121 | 14.479718 | 103.261839 | 1 | 1 | 113.261839 |
| `C-MINLP` | Success | 1.718512 | 6.428014 | 177.539125 | 87.266723 | 44.220795 | 131.487518 | 6 | 3 | 191.487518 |
| Uniform I-II-III | Success | 0.116322 | 0.138624 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| Branch I only | Search exhausted | — | 0.005973 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 1.711182 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.036878 | 0.056654 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| Uniform I-III-II | Success | 0.042668 | 0.064054 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| Layered Branch I | Success | 0.111198 | 0.130267 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| Two entrance classes | Success | 0.111701 | 0.132865 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| First-feasible Branch I | Success | 0.118079 | 0.139331 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |
| Without prefixes | Success | 0.118832 | 0.139684 | 188.541019 | 98.713487 | 2.500000 | 101.213487 | 1 | 1 | 111.213487 |

### Case #78

[Scene input](benchmark/case_078.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.007234 | 0.019346 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |
| `HA*` | Success | 0.015121 | 0.015187 | 136.375573 | 70.513872 | 29.526587 | 100.040459 | 4 | 1 | 140.040459 |
| `CC-A*` | Success (incumbent) | 0.015155 | 0.265475 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |
| `BIAGT` | Success | 0.007030 | 0.007081 | 136.375573 | 70.513872 | 29.526587 | 100.040459 | 4 | 1 | 140.040459 |
| `RRT*-Connect` | Success | 0.006089 | 0.782661 | 123.500515 | 78.556156 | 29.526587 | 108.082743 | 4 | 1 | 148.082743 |
| `BiRRT-HC` | Success | 0.006345 | 0.764005 | 124.275813 | 88.012635 | 9.508862 | 97.521497 | 1 | 1 | 107.521497 |
| `CC-PRM` | Success | 0.007367 | 0.507973 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| `HA*+CG` | Success | 0.013364 | 0.856783 | 136.377841 | 72.277515 | 19.517724 | 91.795239 | 2 | 1 | 111.795239 |
| `HA*+LIOM` | Success | 0.013435 | 3.797734 | 137.148677 | 64.807576 | 13.119018 | 77.926594 | 1 | 1 | 87.926594 |
| `C-MINLP` | Success | 0.006220 | 3.017405 | 129.091620 | 69.765833 | 1.210521 | 70.976354 | 0 | 0 | 70.976354 |
| Uniform I-II-III | Success | 0.007407 | 0.019524 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |
| Branch I only | Success | 0.008096 | 0.020279 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |
| Branch II only | Success | 0.134712 | 0.275021 | 151.130506 | 74.028139 | 2.500000 | 76.528139 | 1 | 1 | 86.528139 |
| Branch III only | Success | 0.109364 | 0.240333 | 139.922851 | 81.034999 | 2.500000 | 83.534999 | 1 | 1 | 93.534999 |
| Uniform I-III-II | Success | 0.007425 | 0.019592 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |
| Layered Branch I | Success | 0.007201 | 0.007276 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Two entrance classes | Success | 0.007761 | 0.020195 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |
| First-feasible Branch I | Success | 0.007429 | 0.007498 | 127.938478 | 79.722736 | 0.000000 | 79.722736 | 0 | 0 | 79.722736 |
| Without prefixes | Success | 0.007407 | 0.019584 | 130.800749 | 70.695665 | 0.000000 | 70.695665 | 0 | 0 | 70.695665 |

### Case #79

[Scene input](benchmark/case_079.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.009572 | 0.017896 | 111.337419 | 60.053727 | 0.000000 | 60.053727 | 0 | 0 | 60.053727 |
| `HA*` | Success | 0.040830 | 0.040972 | 114.553311 | 73.534528 | 29.526587 | 103.061114 | 4 | 0 | 143.061114 |
| `CC-A*` | Success | 0.014618 | 0.236397 | 111.355676 | 59.106578 | 0.000000 | 59.106578 | 0 | 0 | 59.106578 |
| `BIAGT` | Success | 0.007990 | 0.008044 | 111.339647 | 70.279276 | 20.017724 | 90.297000 | 4 | 0 | 130.297000 |
| `RRT*-Connect` | Success | 0.006568 | 0.775733 | 111.899388 | 72.732750 | 30.026587 | 102.759337 | 5 | 0 | 152.759337 |
| `BiRRT-HC` | Success | 0.013119 | 0.871822 | 143.119654 | 103.182655 | 31.026587 | 134.209241 | 4 | 4 | 174.209241 |
| `CC-PRM` | Success | 0.012044 | 0.513861 | 129.408309 | 85.945286 | 5.000000 | 90.945286 | 2 | 2 | 110.945286 |
| `HA*+CG` | Success | 0.039815 | 0.948745 | 114.454993 | 84.065983 | 10.008862 | 94.074845 | 1 | 0 | 104.074845 |
| `HA*+LIOM` | Success | 0.039988 | 3.688088 | 114.480235 | 73.223859 | 4.593736 | 77.817595 | 0 | 0 | 77.817595 |
| `C-MINLP` | Success | 0.008595 | 2.683592 | 111.365011 | 59.444769 | 0.500001 | 59.944770 | 0 | 0 | 59.944770 |
| Uniform I-II-III | Success | 0.008273 | 0.016533 | 111.337419 | 60.053727 | 0.000000 | 60.053727 | 0 | 0 | 60.053727 |
| Branch I only | Success | 0.009065 | 0.017220 | 111.337419 | 60.053727 | 0.000000 | 60.053727 | 0 | 0 | 60.053727 |
| Branch II only | Search exhausted | — | 2.804318 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.060527 | 0.204784 | 127.316330 | 74.205812 | 2.500000 | 76.705812 | 1 | 1 | 86.705812 |
| Uniform I-III-II | Success | 0.008481 | 0.016717 | 111.337419 | 60.053727 | 0.000000 | 60.053727 | 0 | 0 | 60.053727 |
| Layered Branch I | Success | 0.008432 | 0.008506 | 111.313047 | 63.512395 | 0.000000 | 63.512395 | 0 | 0 | 63.512395 |
| Two entrance classes | Success | 0.008402 | 0.016786 | 111.337419 | 60.053727 | 0.000000 | 60.053727 | 0 | 0 | 60.053727 |
| First-feasible Branch I | Success | 0.008232 | 0.008300 | 111.313047 | 63.512395 | 0.000000 | 63.512395 | 0 | 0 | 63.512395 |
| Without prefixes | Success | 0.008221 | 0.016479 | 111.337419 | 60.053727 | 0.000000 | 60.053727 | 0 | 0 | 60.053727 |

### Case #80

[Scene input](benchmark/case_080.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.006017 | 0.006061 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| `HA*` | Success | 0.009546 | 0.009603 | 47.584036 | 37.506825 | 20.017724 | 57.524549 | 3 | 0 | 87.524549 |
| `CC-A*` | Success (incumbent) | 0.009980 | 0.260397 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| `BIAGT` | Success | 0.003734 | 0.003781 | 47.584036 | 37.506825 | 20.017724 | 57.524549 | 3 | 0 | 87.524549 |
| `RRT*-Connect` | Success | 0.003925 | 0.676155 | 47.584036 | 37.506825 | 20.017724 | 57.524549 | 3 | 0 | 87.524549 |
| `BiRRT-HC` | Success | 0.004561 | 0.861017 | 47.902577 | 47.264970 | 0.000000 | 47.264970 | 0 | 0 | 47.264970 |
| `CC-PRM` | Success | 0.003889 | 0.505219 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| `HA*+CG` | Success | 0.009305 | 0.167347 | 47.585996 | 37.664547 | 10.008862 | 47.673409 | 1 | 0 | 57.673409 |
| `HA*+LIOM` | Success | 0.009327 | 1.520407 | 47.857497 | 31.781552 | 4.952639 | 36.734191 | 0 | 0 | 36.734191 |
| `C-MINLP` | Success | 0.003742 | 0.394105 | 48.136114 | 28.989159 | 2.794605 | 31.783764 | 0 | 0 | 31.783764 |
| Uniform I-II-III | Success | 0.004616 | 0.004659 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| Branch I only | Success | 0.006168 | 0.006296 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| Branch II only | Search exhausted | — | 4.044985 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.016686 | 0.070067 | 50.508714 | 49.392169 | 2.500000 | 51.892169 | 1 | 1 | 61.892169 |
| Uniform I-III-II | Success | 0.004536 | 0.004583 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| Layered Branch I | Success | 0.004453 | 0.004498 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| Two entrance classes | Success | 0.004478 | 0.004522 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| First-feasible Branch I | Success | 0.004479 | 0.004526 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |
| Without prefixes | Success | 0.004552 | 0.004597 | 48.282041 | 40.105070 | 0.000000 | 40.105070 | 0 | 0 | 40.105070 |

### Case #81

[Scene input](benchmark/case_081.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 2.095651 | 2.168704 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| `HA*` | Success | 0.615188 | 0.616695 | 132.307899 | 80.253431 | 35.711933 | 115.965364 | 7 | 1 | 185.965364 |
| `CC-A*` | Timeout | — | 9.814370 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.033892 | 0.033992 | 129.285593 | 84.094483 | 37.211933 | 121.306416 | 6 | 2 | 181.306416 |
| `RRT*-Connect` | Success | 0.023380 | 0.841471 | 143.318041 | 106.797899 | 77.570898 | 184.368797 | 10 | 5 | 284.368797 |
| `BiRRT-HC` | Success | 0.053355 | 1.044089 | 308.293487 | 222.571090 | 57.548742 | 280.119833 | 8 | 8 | 360.119833 |
| `CC-PRM` | Success | 0.051831 | 0.552437 | 251.614070 | 176.167559 | 5.000000 | 181.167559 | 2 | 2 | 201.167559 |
| `HA*+CG` | Success | 0.615178 | 1.930798 | 132.359616 | 90.749937 | 10.008862 | 100.758800 | 1 | 1 | 110.758800 |
| `HA*+LIOM` | Success | 0.604565 | 4.154849 | 132.282606 | 57.465815 | 9.682611 | 67.148427 | 1 | 1 | 77.148427 |
| `C-MINLP` | Success | 0.460879 | 4.262847 | 147.001838 | 94.000377 | 39.035449 | 133.035826 | 5 | 2 | 183.035826 |
| Uniform I-II-III | Success | 2.337113 | 2.415743 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| Branch I only | Branch-I budget | — | 0.267752 | — | — | — | — | — | — | — |
| Branch II only | Success | 3.083978 | 3.201756 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| Branch III only | Search exhausted | — | 0.451778 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 2.727356 | 2.807589 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| Layered Branch I | Success | 2.113530 | 2.191600 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| Two entrance classes | Success | 2.062401 | 2.140173 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| First-feasible Branch I | Success | 2.235985 | 2.316619 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |
| Without prefixes | Success | 2.130815 | 2.206888 | 298.533391 | 136.943101 | 2.500000 | 139.443101 | 1 | 1 | 149.443101 |

### Case #82

[Scene input](benchmark/case_082.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.380510 | 0.451523 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |
| `HA*` | Success | 0.016330 | 0.016393 | 78.020050 | 49.819412 | 29.026587 | 78.845999 | 3 | 1 | 108.845999 |
| `CC-A*` | Success (incumbent) | 0.308093 | 0.558801 | 74.820270 | 61.395458 | 2.500000 | 63.895458 | 1 | 1 | 73.895458 |
| `BIAGT` | Success | 0.009291 | 0.009347 | 78.020050 | 49.819412 | 29.026587 | 78.845999 | 3 | 1 | 108.845999 |
| `RRT*-Connect` | Success | 0.011825 | 1.012381 | 92.385283 | 68.997083 | 58.053173 | 127.050257 | 7 | 3 | 197.050257 |
| `BiRRT-HC` | Success | 0.058757 | 1.074672 | 133.170857 | 125.261467 | 33.526587 | 158.788054 | 5 | 5 | 208.788054 |
| `CC-PRM` | Success | 0.464834 | 0.966008 | 124.350695 | 100.461887 | 7.500000 | 107.961887 | 3 | 3 | 137.961887 |
| `HA*+CG` | Success | 0.018115 | 0.361870 | 78.020050 | 49.819369 | 29.026587 | 78.845955 | 3 | 1 | 108.845955 |
| `HA*+LIOM` | Success | 0.016041 | 2.532296 | 79.157116 | 56.488032 | 12.235423 | 68.723455 | 1 | 1 | 78.723455 |
| `C-MINLP` | Success | 0.093780 | 0.683243 | 104.840364 | 45.752832 | 2.500000 | 48.252832 | 1 | 1 | 58.252832 |
| Uniform I-II-III | Success | 0.392456 | 0.464168 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |
| Branch I only | Search exhausted | — | 0.033305 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.374759 | 0.452058 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |
| Branch III only | Success | 0.111293 | 0.197226 | 82.568418 | 52.141271 | 2.500000 | 54.641271 | 1 | 1 | 64.641271 |
| Uniform I-III-II | Success | 0.140206 | 0.221881 | 82.568418 | 52.141271 | 2.500000 | 54.641271 | 1 | 1 | 64.641271 |
| Layered Branch I | Success | 0.350659 | 0.419561 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |
| Two entrance classes | Success | 0.370592 | 0.446257 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |
| First-feasible Branch I | Success | 0.400591 | 0.477317 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |
| Without prefixes | Success | 0.398543 | 0.475901 | 88.940850 | 54.287342 | 2.500000 | 56.787342 | 1 | 1 | 66.787342 |

### Case #83

[Scene input](benchmark/case_083.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.012313 | 0.029567 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |
| `HA*` | Success | 0.017551 | 0.017615 | 103.146050 | 63.837668 | 20.017724 | 83.855392 | 3 | 0 | 113.855392 |
| `CC-A*` | Success (incumbent) | 0.018311 | 0.268521 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |
| `BIAGT` | Success | 0.009893 | 0.009938 | 103.146050 | 63.837668 | 20.017724 | 83.855392 | 3 | 0 | 113.855392 |
| `RRT*-Connect` | Success | 0.009991 | 1.019806 | 103.114168 | 65.251839 | 29.526587 | 94.778426 | 4 | 1 | 134.778426 |
| `BiRRT-HC` | Success | 0.009942 | 1.023008 | 104.200467 | 71.261311 | 0.000000 | 71.261311 | 0 | 0 | 71.261311 |
| `CC-PRM` | Success | 0.010223 | 0.511448 | 105.250809 | 64.229792 | 0.000000 | 64.229792 | 0 | 0 | 64.229792 |
| `HA*+CG` | Success | 0.018969 | 1.201991 | 103.281722 | 65.476357 | 10.008862 | 75.485219 | 1 | 0 | 85.485219 |
| `HA*+LIOM` | Success | 0.020313 | 3.554521 | 103.192807 | 58.165930 | 4.974457 | 63.140388 | 0 | 0 | 63.140388 |
| `C-MINLP` | Success | 0.009899 | 2.998241 | 103.146050 | 63.837668 | 20.017724 | 83.855392 | 3 | 0 | 113.855392 |
| Uniform I-II-III | Success | 0.010755 | 0.028111 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |
| Branch I only | Success | 0.011725 | 0.030296 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |
| Branch II only | Search exhausted | — | 4.711140 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.147370 | 0.466981 | 116.552983 | 69.854482 | 2.500000 | 72.354482 | 1 | 1 | 82.354482 |
| Uniform I-III-II | Success | 0.011008 | 0.030235 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |
| Layered Branch I | Success | 0.011083 | 0.011143 | 105.249755 | 65.749056 | 0.000000 | 65.749056 | 0 | 0 | 65.749056 |
| Two entrance classes | Success | 0.010875 | 0.028142 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |
| First-feasible Branch I | Success | 0.010665 | 0.010723 | 105.249755 | 65.749056 | 0.000000 | 65.749056 | 0 | 0 | 65.749056 |
| Without prefixes | Success | 0.010766 | 0.027924 | 107.339785 | 58.631494 | 0.000000 | 58.631494 | 0 | 0 | 58.631494 |

### Case #84

[Scene input](benchmark/case_084.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 1.401360 | 1.596408 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| `HA*` | Success | 0.017366 | 0.017428 | 155.053357 | 86.222933 | 29.526587 | 115.749519 | 4 | 1 | 155.749519 |
| `CC-A*` | Timeout | — | 9.815065 | — | — | — | — | — | — | — |
| `BIAGT` | Success | 0.015543 | 0.015605 | 155.204152 | 86.513093 | 29.526587 | 116.039680 | 4 | 1 | 156.039680 |
| `RRT*-Connect` | Success | 0.008535 | 0.890870 | 144.769198 | 95.297504 | 39.535449 | 134.832953 | 6 | 1 | 194.832953 |
| `BiRRT-HC` | Success | 0.019092 | 1.024559 | 154.947359 | 108.545524 | 9.508862 | 118.054386 | 1 | 1 | 128.054386 |
| `CC-PRM` | Success | 0.030779 | 0.531731 | 201.781360 | 143.577969 | 12.500000 | 156.077969 | 5 | 5 | 206.077969 |
| `HA*+CG` | Success | 0.016844 | 0.887823 | 155.185349 | 85.703633 | 19.517724 | 105.221357 | 2 | 1 | 125.221357 |
| `HA*+LIOM` | Success | 0.017793 | 4.237285 | 155.124564 | 79.875137 | 14.433926 | 94.309063 | 1 | 1 | 104.309063 |
| `C-MINLP` | Success | 8.565368 | 9.535641 | 221.714309 | 83.681816 | 8.200330 | 91.882146 | 3 | 3 | 121.882146 |
| Uniform I-II-III | Success | 1.465361 | 1.675834 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| Branch I only | Search exhausted | — | 0.033286 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 1.345710 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.445822 | 0.646186 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| Uniform I-III-II | Success | 0.586779 | 0.789680 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| Layered Branch I | Success | 1.447094 | 1.643542 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| Two entrance classes | Success | 1.382382 | 1.587860 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| First-feasible Branch I | Success | 1.468100 | 1.671118 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |
| Without prefixes | Success | 1.467139 | 1.669896 | 148.931985 | 107.972274 | 2.500000 | 110.472274 | 1 | 1 | 120.472274 |

### Case #85

[Scene input](benchmark/case_085.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.005176 | 0.011517 | 75.500106 | 44.212885 | 0.000000 | 44.212885 | 0 | 0 | 44.212885 |
| `HA*` | Success | 0.009600 | 0.009658 | 75.236503 | 50.425065 | 20.017724 | 70.442789 | 3 | 0 | 100.442789 |
| `CC-A*` | Success | 0.010185 | 0.181546 | 75.572322 | 41.214827 | 0.000000 | 41.214827 | 0 | 0 | 41.214827 |
| `BIAGT` | Success | 0.005940 | 0.005994 | 75.236503 | 50.425065 | 20.017724 | 70.442789 | 3 | 0 | 100.442789 |
| `RRT*-Connect` | Success | 0.004444 | 0.678082 | 75.236503 | 50.425065 | 20.017724 | 70.442789 | 3 | 0 | 100.442789 |
| `BiRRT-HC` | Success | 0.005896 | 0.816081 | 75.308907 | 58.514914 | 0.000000 | 58.514914 | 0 | 0 | 58.514914 |
| `CC-PRM` | Success | 0.006102 | 0.506407 | 75.377869 | 50.560355 | 0.000000 | 50.560355 | 0 | 0 | 50.560355 |
| `HA*+CG` | Success | 0.009473 | 0.518634 | 75.245945 | 51.952796 | 10.008862 | 61.961659 | 1 | 0 | 71.961659 |
| `HA*+LIOM` | Success | 0.012666 | 2.337147 | 75.362862 | 46.591486 | 1.671326 | 48.262812 | 0 | 0 | 48.262812 |
| `C-MINLP` | Success | 0.004535 | 2.150927 | 75.236503 | 50.425065 | 20.017724 | 70.442789 | 3 | 0 | 100.442789 |
| Uniform I-II-III | Success | 0.005239 | 0.011582 | 75.500106 | 44.212885 | 0.000000 | 44.212885 | 0 | 0 | 44.212885 |
| Branch I only | Success | 0.005897 | 0.012558 | 75.500106 | 44.212885 | 0.000000 | 44.212885 | 0 | 0 | 44.212885 |
| Branch II only | Search exhausted | — | 2.352155 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.048834 | 0.148093 | 91.378842 | 57.814753 | 2.500000 | 60.314753 | 1 | 1 | 70.314753 |
| Uniform I-III-II | Success | 0.005340 | 0.012031 | 75.500106 | 44.212885 | 0.000000 | 44.212885 | 0 | 0 | 44.212885 |
| Layered Branch I | Success | 0.005298 | 0.005344 | 75.376723 | 51.123031 | 0.000000 | 51.123031 | 0 | 0 | 51.123031 |
| Two entrance classes | Success | 0.005476 | 0.011987 | 75.500106 | 44.212885 | 0.000000 | 44.212885 | 0 | 0 | 44.212885 |
| First-feasible Branch I | Success | 0.005351 | 0.005397 | 75.376723 | 51.123031 | 0.000000 | 51.123031 | 0 | 0 | 51.123031 |
| Without prefixes | Success | 0.005449 | 0.012083 | 75.500106 | 44.212885 | 0.000000 | 44.212885 | 0 | 0 | 44.212885 |

### Case #86

[Scene input](benchmark/case_086.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.008758 | 0.020438 | 131.908855 | 72.360566 | 0.000000 | 72.360566 | 0 | 0 | 72.360566 |
| `HA*` | Success | 0.013319 | 0.013391 | 131.648165 | 78.693988 | 20.017724 | 98.711713 | 3 | 0 | 128.711713 |
| `CC-A*` | Success (incumbent) | 0.013110 | 0.263407 | 131.976566 | 69.417016 | 0.000000 | 69.417016 | 0 | 0 | 69.417016 |
| `BIAGT` | Success | 0.007420 | 0.007469 | 131.648165 | 78.693988 | 20.017724 | 98.711713 | 3 | 0 | 128.711713 |
| `RRT*-Connect` | Success | 0.009043 | 0.779844 | 131.648165 | 78.693988 | 20.017724 | 98.711713 | 3 | 0 | 128.711713 |
| `BiRRT-HC` | Success | 0.007461 | 1.003937 | 131.723150 | 86.814912 | 0.000000 | 86.814912 | 0 | 0 | 86.814912 |
| `CC-PRM` | Success | 0.007556 | 0.507882 | 131.792685 | 78.508607 | 0.000000 | 78.508607 | 0 | 0 | 78.508607 |
| `HA*+CG` | Success | 0.014269 | 3.014574 | 131.648165 | 78.693988 | 20.017724 | 98.711713 | 3 | 0 | 128.711713 |
| `HA*+LIOM` | Success | 0.013707 | 3.941658 | 131.674111 | 73.004562 | 4.801855 | 77.806418 | 0 | 0 | 77.806418 |
| `C-MINLP` | Success | 0.007512 | 3.469324 | 131.954067 | 69.405663 | 0.000000 | 69.405663 | 0 | 0 | 69.405663 |
| Uniform I-II-III | Success | 0.008501 | 0.020568 | 131.908855 | 72.360566 | 0.000000 | 72.360566 | 0 | 0 | 72.360566 |
| Branch I only | Success | 0.008321 | 0.020052 | 131.908855 | 72.360566 | 0.000000 | 72.360566 | 0 | 0 | 72.360566 |
| Branch II only | Search exhausted | — | 1.248797 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.038329 | 0.196718 | 147.286068 | 85.640234 | 2.500000 | 88.140234 | 1 | 1 | 98.140234 |
| Uniform I-III-II | Success | 0.008316 | 0.020015 | 131.908855 | 72.360566 | 0.000000 | 72.360566 | 0 | 0 | 72.360566 |
| Layered Branch I | Success | 0.008276 | 0.008347 | 131.791517 | 79.304043 | 0.000000 | 79.304043 | 0 | 0 | 79.304043 |
| Two entrance classes | Success | 0.008193 | 0.019801 | 131.908855 | 72.360566 | 0.000000 | 72.360566 | 0 | 0 | 72.360566 |
| First-feasible Branch I | Success | 0.008245 | 0.008309 | 131.791517 | 79.304043 | 0.000000 | 79.304043 | 0 | 0 | 79.304043 |
| Without prefixes | Success | 0.008401 | 0.020154 | 131.908855 | 72.360566 | 0.000000 | 72.360566 | 0 | 0 | 72.360566 |

### Case #87

[Scene input](benchmark/case_087.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.228690 | 0.333269 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| `HA*` | Success | 0.011931 | 0.011986 | 68.828640 | 41.908871 | 29.026587 | 70.935458 | 3 | 1 | 100.935458 |
| `CC-A*` | Success (incumbent) | 0.492147 | 0.743066 | 72.153837 | 90.816726 | 2.500000 | 93.316726 | 1 | 1 | 103.316726 |
| `BIAGT` | Success | 0.004558 | 0.004603 | 68.228420 | 48.037734 | 29.526587 | 77.564320 | 4 | 1 | 117.564320 |
| `RRT*-Connect` | Success | 0.004756 | 0.804007 | 67.468736 | 48.524282 | 29.526587 | 78.050869 | 4 | 1 | 118.050869 |
| `BiRRT-HC` | Success | 0.004778 | 0.883647 | 67.596066 | 55.706303 | 9.508862 | 65.215165 | 1 | 1 | 75.215165 |
| `CC-PRM` | Success | 0.004929 | 0.505465 | 71.654140 | 54.212540 | 2.500000 | 56.712540 | 1 | 1 | 66.712540 |
| `HA*+CG` | Success | 0.010054 | 0.392997 | 68.828640 | 41.908871 | 29.026587 | 70.935458 | 3 | 1 | 100.935458 |
| `HA*+LIOM` | Success | 0.010047 | 1.911924 | 68.536840 | 45.348591 | 10.843504 | 56.192095 | 1 | 1 | 66.192095 |
| `C-MINLP` | Success | 0.013629 | 1.049835 | 116.938670 | 47.624911 | 4.823503 | 52.448414 | 1 | 1 | 62.448414 |
| Uniform I-II-III | Success | 0.250481 | 0.356411 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Branch I only | Search exhausted | — | 0.008865 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.260021 | 0.502343 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Branch III only | Success | 0.111941 | 0.212982 | 80.530303 | 51.459654 | 2.500000 | 53.959654 | 1 | 1 | 63.959654 |
| Uniform I-III-II | Success | 0.121487 | 0.223315 | 80.530303 | 51.459654 | 2.500000 | 53.959654 | 1 | 1 | 63.959654 |
| Layered Branch I | Success | 0.234711 | 0.342769 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Two entrance classes | Success | 0.241513 | 0.346428 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| First-feasible Branch I | Success | 0.242567 | 0.351960 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |
| Without prefixes | Success | 0.240445 | 0.352355 | 79.777458 | 53.210670 | 2.500000 | 55.710670 | 1 | 1 | 65.710670 |

### Case #88

[Scene input](benchmark/case_088.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.454409 | 0.575599 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |
| `HA*` | Success | 0.017652 | 0.017725 | 78.824368 | 50.240477 | 29.026587 | 79.267063 | 3 | 1 | 109.267063 |
| `CC-A*` | Success (incumbent) | 0.328334 | 0.578968 | 70.904033 | 57.643784 | 2.500000 | 60.143784 | 1 | 1 | 70.143784 |
| `BIAGT` | Success | 0.007729 | 0.007773 | 78.824368 | 50.240477 | 29.026587 | 79.267063 | 3 | 1 | 109.267063 |
| `RRT*-Connect` | Success | 0.008289 | 1.019732 | 81.101945 | 59.716159 | 57.553173 | 117.269332 | 6 | 4 | 177.269332 |
| `BiRRT-HC` | Success | 0.019622 | 1.036408 | 132.516209 | 109.129571 | 28.526587 | 137.656158 | 3 | 3 | 167.656158 |
| `CC-PRM` | Success | 0.082482 | 0.582919 | 114.318593 | 101.813948 | 7.500000 | 109.313948 | 3 | 3 | 139.313948 |
| `HA*+CG` | Success | 0.016018 | 0.476996 | 78.824368 | 50.240477 | 29.026587 | 79.267063 | 3 | 1 | 109.267063 |
| `HA*+LIOM` | Success | 0.015884 | 2.708591 | 80.085292 | 56.084400 | 12.354907 | 68.439307 | 1 | 1 | 78.439307 |
| `C-MINLP` | Success | 0.092358 | 3.221249 | 106.002142 | 44.425004 | 2.500000 | 46.925004 | 1 | 1 | 56.925004 |
| Uniform I-II-III | Success | 0.622959 | 0.751998 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |
| Branch I only | Branch-I budget | — | 0.253296 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.352973 | 0.472342 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |
| Branch III only | Success | 0.105155 | 0.285767 | 82.587338 | 50.824063 | 2.500000 | 53.324063 | 1 | 1 | 63.324063 |
| Uniform I-III-II | Success | 0.364917 | 0.554558 | 82.587338 | 50.824063 | 2.500000 | 53.324063 | 1 | 1 | 63.324063 |
| Layered Branch I | Success | 0.379181 | 0.505133 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |
| Two entrance classes | Success | 0.372101 | 0.500719 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |
| First-feasible Branch I | Success | 0.475913 | 0.602347 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |
| Without prefixes | Success | 0.457960 | 0.578373 | 87.160814 | 53.647286 | 2.500000 | 56.147286 | 1 | 1 | 66.147286 |

### Case #89

[Scene input](benchmark/case_089.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.004220 | 0.008694 | 91.956712 | 51.229174 | 0.000000 | 51.229174 | 0 | 0 | 51.229174 |
| `HA*` | Success | 0.009303 | 0.009354 | 91.865215 | 56.916112 | 20.017724 | 76.933836 | 3 | 0 | 106.933836 |
| `CC-A*` | Success | 0.007835 | 0.126865 | 91.986876 | 49.422123 | 0.000000 | 49.422123 | 0 | 0 | 49.422123 |
| `BIAGT` | Success | 0.003168 | 0.003204 | 91.865215 | 56.916112 | 20.017724 | 76.933836 | 3 | 0 | 106.933836 |
| `RRT*-Connect` | Success | 0.003746 | 0.427349 | 91.865215 | 56.916112 | 20.017724 | 76.933836 | 3 | 0 | 106.933836 |
| `BiRRT-HC` | Success | 0.003267 | 0.545648 | 91.895147 | 57.469922 | 0.000000 | 57.469922 | 0 | 0 | 57.469922 |
| `CC-PRM` | Success | 0.003582 | 0.504275 | 91.921887 | 53.897752 | 0.000000 | 53.897752 | 0 | 0 | 53.897752 |
| `HA*+CG` | Success | 0.007053 | 0.362317 | 91.980419 | 58.375474 | 10.008862 | 68.384336 | 1 | 0 | 78.384336 |
| `HA*+LIOM` | Success | 0.007418 | 2.756403 | 91.878517 | 53.530750 | 4.847716 | 58.378467 | 0 | 0 | 58.378467 |
| `C-MINLP` | Success | 0.003273 | 2.530106 | 91.978624 | 49.417941 | 0.000000 | 49.417941 | 0 | 0 | 49.417941 |
| Uniform I-II-III | Success | 0.003974 | 0.008547 | 91.956712 | 51.229174 | 0.000000 | 51.229174 | 0 | 0 | 51.229174 |
| Branch I only | Success | 0.004039 | 0.008669 | 91.956712 | 51.229174 | 0.000000 | 51.229174 | 0 | 0 | 51.229174 |
| Branch II only | Success | 0.168605 | 0.389717 | 166.674357 | 81.746041 | 2.500000 | 84.246041 | 1 | 1 | 94.246041 |
| Branch III only | Success | 0.076780 | 0.175813 | 107.694180 | 64.612679 | 2.500000 | 67.112679 | 1 | 1 | 77.112679 |
| Uniform I-III-II | Success | 0.003936 | 0.008409 | 91.956712 | 51.229174 | 0.000000 | 51.229174 | 0 | 0 | 51.229174 |
| Layered Branch I | Success | 0.003973 | 0.004008 | 91.921878 | 55.411074 | 0.000000 | 55.411074 | 0 | 0 | 55.411074 |
| Two entrance classes | Success | 0.003858 | 0.008623 | 91.956712 | 51.229174 | 0.000000 | 51.229174 | 0 | 0 | 51.229174 |
| First-feasible Branch I | Success | 0.004041 | 0.004080 | 91.921878 | 55.411074 | 0.000000 | 55.411074 | 0 | 0 | 55.411074 |
| Without prefixes | Success | 0.003878 | 0.008453 | 91.956712 | 51.229174 | 0.000000 | 51.229174 | 0 | 0 | 51.229174 |

### Case #90

[Scene input](benchmark/case_090.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.331024 | 0.486623 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |
| `HA*` | Success | 0.015625 | 0.015683 | 70.568165 | 49.468278 | 29.526587 | 78.994864 | 4 | 1 | 118.994864 |
| `CC-A*` | Success (incumbent) | 0.250796 | 0.501252 | 73.751138 | 64.428583 | 2.500000 | 66.928583 | 1 | 1 | 76.928583 |
| `BIAGT` | Success | 0.008856 | 0.008903 | 70.568165 | 49.468278 | 29.526587 | 78.994864 | 4 | 1 | 118.994864 |
| `RRT*-Connect` | Success | 0.007051 | 1.013126 | 68.875126 | 50.740353 | 29.526587 | 80.266940 | 4 | 1 | 120.266940 |
| `BiRRT-HC` | Success | 0.009249 | 1.017915 | 69.123763 | 60.283432 | 9.508862 | 69.792294 | 1 | 1 | 79.792294 |
| `CC-PRM` | Success | 0.008601 | 0.509294 | 73.312715 | 59.023437 | 2.500000 | 61.523437 | 1 | 1 | 71.523437 |
| `HA*+CG` | Success | 0.016860 | 0.946788 | 70.570228 | 49.842275 | 19.517724 | 69.359999 | 2 | 1 | 89.359999 |
| `HA*+LIOM` | Success | 0.015618 | 2.522221 | 71.969811 | 44.453098 | 13.226564 | 57.679663 | 1 | 1 | 67.679663 |
| `C-MINLP` | Success | 0.044871 | 2.833906 | 97.693947 | 46.359119 | 6.638355 | 52.997475 | 1 | 1 | 62.997475 |
| Uniform I-II-III | Success | 0.358051 | 0.521657 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |
| Branch I only | Search exhausted | — | 0.013007 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.348106 | 0.656085 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |
| Branch III only | Success | 0.220248 | 0.382611 | 83.506751 | 51.324241 | 2.500000 | 53.824241 | 1 | 1 | 63.824241 |
| Uniform I-III-II | Success | 0.189424 | 0.352173 | 83.506751 | 51.324241 | 2.500000 | 53.824241 | 1 | 1 | 63.824241 |
| Layered Branch I | Success | 0.329236 | 0.487492 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |
| Two entrance classes | Success | 0.349617 | 0.512701 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |
| First-feasible Branch I | Success | 0.353120 | 0.524609 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |
| Without prefixes | Success | 0.340441 | 0.503818 | 79.524606 | 53.869288 | 2.500000 | 56.369288 | 1 | 1 | 66.369288 |

### Case #91

[Scene input](benchmark/case_091.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.128794 | 0.257270 | 136.330750 | 67.538161 | 2.500000 | 70.038161 | 1 | 1 | 80.038161 |
| `HA*` | Success | 0.012790 | 0.012847 | 127.268399 | 65.010393 | 29.526587 | 94.536980 | 4 | 1 | 134.536980 |
| `CC-A*` | Success (incumbent) | 0.042246 | 0.292653 | 158.055332 | 100.717949 | 2.500000 | 103.217949 | 1 | 1 | 113.217949 |
| `BIAGT` | Success | 0.006386 | 0.006431 | 127.268399 | 65.010393 | 29.526587 | 94.536980 | 4 | 1 | 134.536980 |
| `RRT*-Connect` | Success | 0.007199 | 0.612988 | 127.291905 | 83.358635 | 39.535449 | 122.894084 | 6 | 1 | 182.894084 |
| `BiRRT-HC` | Success | 0.009586 | 0.878830 | 186.789331 | 131.374806 | 12.008862 | 143.383668 | 2 | 2 | 163.383668 |
| `CC-PRM` | Success | 0.040639 | 0.541290 | 148.951820 | 115.543668 | 7.500000 | 123.043668 | 3 | 3 | 153.043668 |
| `HA*+CG` | Success | 0.012802 | 0.588104 | 127.326298 | 67.129518 | 19.517724 | 86.647242 | 2 | 1 | 106.647242 |
| `HA*+LIOM` | Success | 0.014148 | 3.747138 | 127.834227 | 61.191165 | 10.707470 | 71.898636 | 1 | 1 | 81.898636 |
| `C-MINLP` | Success | 0.033071 | 3.747191 | 157.213768 | 67.534059 | 20.017724 | 87.551784 | 3 | 1 | 117.551784 |
| Uniform I-II-III | Success | 0.055472 | 0.064842 | 185.135930 | 102.725611 | 0.000000 | 102.725611 | 0 | 0 | 102.725611 |
| Branch I only | Success | 0.126356 | 0.134400 | 185.135930 | 102.725611 | 0.000000 | 102.725611 | 0 | 0 | 102.725611 |
| Branch II only | Success | 0.133745 | 0.272271 | 136.330750 | 67.538161 | 2.500000 | 70.038161 | 1 | 1 | 80.038161 |
| Branch III only | Success | 0.073667 | 0.207538 | 136.617978 | 80.387323 | 2.500000 | 82.887323 | 1 | 1 | 92.887323 |
| Uniform I-III-II | Success | 0.053428 | 0.060554 | 185.135930 | 102.725611 | 0.000000 | 102.725611 | 0 | 0 | 102.725611 |
| Layered Branch I | Success | 0.129693 | 0.258265 | 136.330750 | 67.538161 | 2.500000 | 70.038161 | 1 | 1 | 80.038161 |
| Two entrance classes | Success | 0.134914 | 0.273501 | 136.330750 | 67.538161 | 2.500000 | 70.038161 | 1 | 1 | 80.038161 |
| First-feasible Branch I | Success | 0.136981 | 0.275721 | 136.330750 | 67.538161 | 2.500000 | 70.038161 | 1 | 1 | 80.038161 |
| Without prefixes | Success | 0.134538 | 0.272683 | 136.330750 | 67.538161 | 2.500000 | 70.038161 | 1 | 1 | 80.038161 |

### Case #92

[Scene input](benchmark/case_092.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.132349 | 0.250659 | 126.781213 | 64.844778 | 2.500000 | 67.344778 | 1 | 1 | 77.344778 |
| `HA*` | Success | 0.011477 | 0.011542 | 117.732265 | 62.353204 | 29.526587 | 91.879790 | 4 | 1 | 131.879790 |
| `CC-A*` | Success (incumbent) | 0.268945 | 0.520050 | 148.648813 | 112.974664 | 2.500000 | 115.474664 | 1 | 1 | 125.474664 |
| `BIAGT` | Success | 0.006157 | 0.006218 | 117.732265 | 62.353204 | 29.526587 | 91.879790 | 4 | 1 | 131.879790 |
| `RRT*-Connect` | Success | 0.006131 | 0.593606 | 119.346375 | 70.675271 | 39.535449 | 110.210720 | 6 | 1 | 170.210720 |
| `BiRRT-HC` | Success | 0.010349 | 0.806734 | 180.804467 | 123.250358 | 12.008862 | 135.259221 | 2 | 2 | 155.259221 |
| `CC-PRM` | Success | 0.017513 | 0.518013 | 137.119940 | 100.252767 | 7.500000 | 107.752767 | 3 | 3 | 137.752767 |
| `HA*+CG` | Success | 0.011069 | 1.314910 | 117.818538 | 64.785711 | 19.517724 | 84.303435 | 2 | 1 | 104.303435 |
| `HA*+LIOM` | Success | 0.012922 | 2.971666 | 119.172620 | 59.321807 | 8.532755 | 67.854562 | 1 | 1 | 77.854562 |
| `C-MINLP` | Success | 0.013827 | 3.262293 | 139.221480 | 65.163478 | 25.203071 | 90.366549 | 4 | 1 | 130.366549 |
| Uniform I-II-III | Success | 0.049303 | 0.056255 | 181.891441 | 111.328220 | 0.000000 | 111.328220 | 0 | 0 | 111.328220 |
| Branch I only | Success | 0.049078 | 0.056124 | 181.891441 | 111.328220 | 0.000000 | 111.328220 | 0 | 0 | 111.328220 |
| Branch II only | Success | 0.135026 | 0.259295 | 126.781213 | 64.844778 | 2.500000 | 67.344778 | 1 | 1 | 77.344778 |
| Branch III only | Success | 0.068453 | 0.194788 | 127.382239 | 74.376721 | 2.500000 | 76.876721 | 1 | 1 | 86.876721 |
| Uniform I-III-II | Success | 0.049379 | 0.056067 | 181.891441 | 111.328220 | 0.000000 | 111.328220 | 0 | 0 | 111.328220 |
| Layered Branch I | Success | 0.135669 | 0.254941 | 126.781213 | 64.844778 | 2.500000 | 67.344778 | 1 | 1 | 77.344778 |
| Two entrance classes | Success | 0.135014 | 0.253309 | 126.781213 | 64.844778 | 2.500000 | 67.344778 | 1 | 1 | 77.344778 |
| First-feasible Branch I | Success | 0.134023 | 0.251305 | 126.781213 | 64.844778 | 2.500000 | 67.344778 | 1 | 1 | 77.344778 |
| Without prefixes | Success | 0.137689 | 0.258754 | 126.781213 | 64.844778 | 2.500000 | 67.344778 | 1 | 1 | 77.344778 |

### Case #93

[Scene input](benchmark/case_093.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.009941 | 0.025032 | 95.780214 | 52.943797 | 0.000000 | 52.943797 | 0 | 0 | 52.943797 |
| `HA*` | Success | 0.017347 | 0.017412 | 95.435408 | 60.826777 | 20.017724 | 80.844501 | 3 | 0 | 110.844501 |
| `CC-A*` | Success (incumbent) | 0.019891 | 0.270142 | 95.868873 | 51.363099 | 0.000000 | 51.363099 | 0 | 0 | 51.363099 |
| `BIAGT` | Success | 0.010846 | 0.010903 | 95.435408 | 60.826777 | 20.017724 | 80.844501 | 3 | 0 | 110.844501 |
| `RRT*-Connect` | Success | 0.009629 | 1.011697 | 95.435408 | 60.826777 | 20.017724 | 80.844501 | 3 | 0 | 110.844501 |
| `BiRRT-HC` | Success | 0.009158 | 1.011085 | 95.529329 | 69.548211 | 0.000000 | 69.548211 | 0 | 0 | 69.548211 |
| `CC-PRM` | Success | 0.009435 | 0.510554 | 95.618125 | 61.501179 | 0.000000 | 61.501179 | 0 | 0 | 61.501179 |
| `HA*+CG` | Success | 0.016628 | 0.918200 | 95.452499 | 61.507512 | 10.008862 | 71.516374 | 1 | 0 | 81.516374 |
| `HA*+LIOM` | Success | 0.016690 | 3.361163 | 95.476045 | 54.169590 | 4.945539 | 59.115129 | 0 | 0 | 59.115129 |
| `C-MINLP` | Success | 0.009398 | 2.807247 | 95.835474 | 51.346366 | 0.500021 | 51.846387 | 0 | 0 | 51.846387 |
| Uniform I-II-III | Success | 0.010108 | 0.025223 | 95.780214 | 52.943797 | 0.000000 | 52.943797 | 0 | 0 | 52.943797 |
| Branch I only | Success | 0.010415 | 0.056354 | 95.780214 | 52.943797 | 0.000000 | 52.943797 | 0 | 0 | 52.943797 |
| Branch II only | Search exhausted | — | 4.774674 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.113893 | 0.441471 | 111.022713 | 67.744037 | 2.500000 | 70.244037 | 1 | 1 | 80.244037 |
| Uniform I-III-II | Success | 0.010275 | 0.025381 | 95.780214 | 52.943797 | 0.000000 | 52.943797 | 0 | 0 | 52.943797 |
| Layered Branch I | Success | 0.010263 | 0.010326 | 95.617248 | 61.829030 | 0.000000 | 61.829030 | 0 | 0 | 61.829030 |
| Two entrance classes | Success | 0.009969 | 0.025220 | 95.780214 | 52.943797 | 0.000000 | 52.943797 | 0 | 0 | 52.943797 |
| First-feasible Branch I | Success | 0.009928 | 0.009984 | 95.617248 | 61.829030 | 0.000000 | 61.829030 | 0 | 0 | 61.829030 |
| Without prefixes | Success | 0.009877 | 0.025128 | 95.780214 | 52.943797 | 0.000000 | 52.943797 | 0 | 0 | 52.943797 |

### Case #94

[Scene input](benchmark/case_094.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.304644 | 0.501374 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |
| `HA*` | Success | 0.061256 | 0.061360 | 118.805670 | 77.696457 | 30.026587 | 107.723044 | 5 | 1 | 157.723044 |
| `CC-A*` | Success (incumbent) | 2.667228 | 2.920327 | 145.873186 | 160.045069 | 2.500000 | 162.545069 | 1 | 1 | 172.545069 |
| `BIAGT` | Success | 0.028071 | 0.028171 | 145.424046 | 79.716563 | 39.035449 | 118.752012 | 5 | 1 | 168.752012 |
| `RRT*-Connect` | Success | 0.013210 | 1.026832 | 131.634514 | 86.675908 | 58.553173 | 145.229081 | 8 | 2 | 225.229081 |
| `BiRRT-HC` | Success | 0.016411 | 1.025655 | 148.413043 | 95.665842 | 21.517724 | 117.183566 | 3 | 3 | 147.183566 |
| `CC-PRM` | Success | 0.028307 | 0.529486 | 146.262099 | 94.291803 | 5.000000 | 99.291803 | 2 | 2 | 119.291803 |
| `HA*+CG` | Success | 0.060993 | 3.061325 | 118.805670 | 77.696457 | 30.026587 | 107.723044 | 5 | 1 | 157.723044 |
| `HA*+LIOM` | Success | 0.062950 | 4.529227 | 119.114714 | 67.027637 | 10.376192 | 77.403829 | 1 | 1 | 87.403829 |
| `C-MINLP` | Success | 0.409264 | 4.416360 | 128.732400 | 72.924255 | 30.026587 | 102.950842 | 5 | 1 | 152.950842 |
| Uniform I-II-III | Success | 0.470178 | 0.679953 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |
| Branch I only | Branch-I budget | — | 0.253488 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.217283 | 0.561063 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |
| Branch III only | Success | 0.258603 | 0.704786 | 126.359313 | 74.388342 | 2.500000 | 76.888342 | 1 | 1 | 86.888342 |
| Uniform I-III-II | Success | 0.409307 | 0.707828 | 126.359313 | 74.388342 | 2.500000 | 76.888342 | 1 | 1 | 86.888342 |
| Layered Branch I | Success | 0.218304 | 0.422866 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |
| Two entrance classes | Success | 0.214057 | 0.418988 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |
| First-feasible Branch I | Success | 0.316243 | 0.521267 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |
| Without prefixes | Success | 0.313071 | 0.508906 | 136.782140 | 77.036820 | 2.500000 | 79.536820 | 1 | 1 | 89.536820 |

### Case #95

[Scene input](benchmark/case_095.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.126315 | 0.258159 | 140.064739 | 68.352420 | 2.500000 | 70.852420 | 1 | 1 | 80.852420 |
| `HA*` | Success | 0.012914 | 0.012994 | 131.011850 | 65.888259 | 29.526587 | 95.414846 | 4 | 1 | 135.414846 |
| `CC-A*` | Success (incumbent) | 0.043477 | 0.293892 | 163.881724 | 106.779828 | 2.500000 | 109.279828 | 1 | 1 | 119.279828 |
| `BIAGT` | Success | 0.006587 | 0.006639 | 131.011850 | 65.888259 | 29.526587 | 95.414846 | 4 | 1 | 135.414846 |
| `RRT*-Connect` | Success | 0.009680 | 0.641708 | 174.627494 | 109.258518 | 48.544311 | 157.802829 | 6 | 2 | 217.802829 |
| `BiRRT-HC` | Success | 0.009724 | 1.010523 | 205.830416 | 126.285169 | 14.513293 | 140.798462 | 2 | 2 | 160.798462 |
| `CC-PRM` | Success | 0.013849 | 0.516813 | 195.343510 | 136.263587 | 5.000000 | 141.263587 | 2 | 2 | 161.263587 |
| `HA*+CG` | Success | 0.013818 | 0.655896 | 131.073024 | 69.498043 | 19.517724 | 89.015767 | 2 | 1 | 109.015767 |
| `HA*+LIOM` | Success | 0.013228 | 3.661351 | 131.494774 | 61.557589 | 10.811156 | 72.368745 | 1 | 1 | 82.368745 |
| `C-MINLP` | Success | 0.098503 | 4.008086 | 161.007393 | 70.798000 | 20.017724 | 90.815724 | 3 | 1 | 120.815724 |
| Uniform I-II-III | Success | 0.158568 | 0.167705 | 203.171905 | 122.196889 | 0.000000 | 122.196889 | 0 | 0 | 122.196889 |
| Branch I only | Success | 0.152006 | 0.159772 | 203.171905 | 122.196889 | 0.000000 | 122.196889 | 0 | 0 | 122.196889 |
| Branch II only | Success | 0.128823 | 0.267658 | 140.064739 | 68.352420 | 2.500000 | 70.852420 | 1 | 1 | 80.852420 |
| Branch III only | Success | 0.074650 | 0.216734 | 141.660437 | 82.199071 | 2.500000 | 84.699071 | 1 | 1 | 94.699071 |
| Uniform I-III-II | Success | 0.150457 | 0.158131 | 203.171905 | 122.196889 | 0.000000 | 122.196889 | 0 | 0 | 122.196889 |
| Layered Branch I | Success | 0.132955 | 0.277243 | 140.064739 | 68.352420 | 2.500000 | 70.852420 | 1 | 1 | 80.852420 |
| Two entrance classes | Success | 0.132980 | 0.274948 | 140.064739 | 68.352420 | 2.500000 | 70.852420 | 1 | 1 | 80.852420 |
| First-feasible Branch I | Success | 0.127492 | 0.264007 | 140.064739 | 68.352420 | 2.500000 | 70.852420 | 1 | 1 | 80.852420 |
| Without prefixes | Success | 0.125930 | 0.259788 | 140.064739 | 68.352420 | 2.500000 | 70.852420 | 1 | 1 | 80.852420 |

### Case #96

[Scene input](benchmark/case_096.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.149305 | 0.288785 | 143.537215 | 69.587358 | 2.500000 | 72.087358 | 1 | 1 | 82.087358 |
| `HA*` | Success | 0.013079 | 0.013148 | 133.639579 | 80.538945 | 29.526587 | 110.065531 | 4 | 1 | 150.065531 |
| `CC-A*` | Success (incumbent) | 0.042430 | 0.292795 | 168.594559 | 101.285008 | 2.500000 | 103.785008 | 1 | 1 | 113.785008 |
| `BIAGT` | Success | 0.006948 | 0.007004 | 133.639579 | 80.538945 | 29.526587 | 110.065531 | 4 | 1 | 150.065531 |
| `RRT*-Connect` | Success | 0.006954 | 0.632287 | 138.047428 | 91.793829 | 48.544311 | 140.338140 | 6 | 3 | 200.338140 |
| `BiRRT-HC` | Success | 0.011378 | 1.001102 | 233.209272 | 151.524614 | 12.008862 | 163.533477 | 2 | 2 | 183.533477 |
| `CC-PRM` | Success | 0.011258 | 0.512411 | 138.231738 | 91.804500 | 2.500000 | 94.304500 | 1 | 1 | 104.304500 |
| `HA*+CG` | Success | 0.013635 | 1.731034 | 133.646850 | 83.168533 | 19.517724 | 102.686257 | 2 | 1 | 122.686257 |
| `HA*+LIOM` | Success | 0.013310 | 3.876780 | 133.817046 | 72.876908 | 14.416192 | 87.293100 | 1 | 1 | 97.293100 |
| `C-MINLP` | Success | 0.136547 | 4.198529 | 152.306557 | 72.521440 | 25.203071 | 97.724511 | 4 | 1 | 137.724511 |
| Uniform I-II-III | Success | 0.056181 | 0.063486 | 195.081678 | 117.592104 | 0.000000 | 117.592104 | 0 | 0 | 117.592104 |
| Branch I only | Success | 0.124400 | 0.133869 | 195.081678 | 117.592104 | 0.000000 | 117.592104 | 0 | 0 | 117.592104 |
| Branch II only | Success | 0.252879 | 0.422702 | 143.537215 | 69.587358 | 2.500000 | 72.087358 | 1 | 1 | 82.087358 |
| Branch III only | Success | 0.073807 | 0.254556 | 140.852642 | 84.534790 | 2.500000 | 87.034790 | 1 | 1 | 97.034790 |
| Uniform I-III-II | Success | 0.061602 | 0.069069 | 195.081678 | 117.592104 | 0.000000 | 117.592104 | 0 | 0 | 117.592104 |
| Layered Branch I | Success | 0.152956 | 0.301241 | 143.537215 | 69.587358 | 2.500000 | 72.087358 | 1 | 1 | 82.087358 |
| Two entrance classes | Success | 0.152748 | 0.300485 | 143.537215 | 69.587358 | 2.500000 | 72.087358 | 1 | 1 | 82.087358 |
| First-feasible Branch I | Success | 0.151234 | 0.297819 | 143.537215 | 69.587358 | 2.500000 | 72.087358 | 1 | 1 | 82.087358 |
| Without prefixes | Success | 0.144955 | 0.283484 | 143.537215 | 69.587358 | 2.500000 | 72.087358 | 1 | 1 | 82.087358 |

### Case #97

[Scene input](benchmark/case_097.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.082083 | 0.150693 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| `HA*` | Success | 0.006868 | 0.006911 | 118.127569 | 73.153408 | 29.526587 | 102.679994 | 4 | 1 | 142.679994 |
| `CC-A*` | Success (incumbent) | 0.663604 | 0.915150 | 160.198500 | 117.717326 | 2.500000 | 120.217326 | 1 | 1 | 130.217326 |
| `BIAGT` | Success | 0.006195 | 0.006225 | 118.127569 | 73.153408 | 29.526587 | 102.679994 | 4 | 1 | 142.679994 |
| `RRT*-Connect` | Success | 0.004919 | 0.451100 | 122.283148 | 89.613485 | 68.062035 | 157.675521 | 9 | 3 | 247.675521 |
| `BiRRT-HC` | Success | 0.007784 | 0.553000 | 118.139915 | 86.182245 | 9.508862 | 95.691107 | 1 | 1 | 105.691107 |
| `CC-PRM` | Success | 0.008327 | 0.509273 | 122.208574 | 81.249332 | 2.500000 | 83.749332 | 1 | 1 | 93.749332 |
| `HA*+CG` | Success | 0.006965 | 1.935439 | 118.142601 | 77.372368 | 19.517724 | 96.890092 | 2 | 1 | 116.890092 |
| `HA*+LIOM` | Success | 0.009228 | 3.356811 | 118.174083 | 67.188708 | 14.474423 | 81.663131 | 1 | 1 | 91.663131 |
| `C-MINLP` | Success | 3.828051 | 7.054132 | 118.716075 | 73.751446 | 39.897279 | 113.648725 | 6 | 1 | 173.648725 |
| Uniform I-II-III | Success | 0.082475 | 0.149054 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| Branch I only | Search exhausted | — | 0.004220 | — | — | — | — | — | — | — |
| Branch II only | Success | 0.659251 | 0.722440 | 126.975301 | 88.764428 | 2.500000 | 91.264428 | 1 | 1 | 101.264428 |
| Branch III only | Success | 0.042958 | 0.153755 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| Uniform I-III-II | Success | 0.046980 | 0.118341 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| Layered Branch I | Success | 0.084064 | 0.154959 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| Two entrance classes | Success | 0.083924 | 0.154243 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| First-feasible Branch I | Success | 0.084813 | 0.156508 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |
| Without prefixes | Success | 0.083473 | 0.153151 | 127.216838 | 73.920800 | 2.500000 | 76.420800 | 1 | 1 | 86.420800 |

### Case #98

[Scene input](benchmark/case_098.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.008542 | 0.008771 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| `HA*` | Success | 0.014499 | 0.014567 | 108.570420 | 76.487749 | 30.026587 | 106.514336 | 6 | 1 | 166.514336 |
| `CC-A*` | Success (incumbent) | 0.011911 | 0.262325 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| `BIAGT` | Success | 0.006013 | 0.006056 | 105.604337 | 72.959254 | 39.035449 | 111.994703 | 5 | 1 | 161.994703 |
| `RRT*-Connect` | Success | 0.008542 | 0.453105 | 147.984256 | 102.985724 | 52.044311 | 155.030035 | 9 | 2 | 245.030035 |
| `BiRRT-HC` | Success | 0.009663 | 0.629656 | 152.817928 | 105.260991 | 17.013293 | 122.274284 | 3 | 3 | 152.274284 |
| `CC-PRM` | Success | 0.033984 | 0.534569 | 157.574803 | 108.993021 | 5.000000 | 113.993021 | 2 | 2 | 133.993021 |
| `HA*+CG` | Success | 0.014139 | 1.330365 | 108.572479 | 79.883997 | 14.513293 | 94.397290 | 2 | 1 | 114.397290 |
| `HA*+LIOM` | Success | 0.015457 | 3.827448 | 109.059859 | 63.537702 | 9.502605 | 73.040308 | 1 | 1 | 83.040308 |
| `C-MINLP` | Success | 0.005760 | 2.454303 | 107.118673 | 67.274044 | 20.017724 | 87.291769 | 3 | 0 | 117.291769 |
| Uniform I-II-III | Success | 0.006747 | 0.006929 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| Branch I only | Success | 0.006856 | 0.007046 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| Branch II only | Success | 0.236068 | 0.409379 | 136.206320 | 70.214354 | 2.500000 | 72.714354 | 1 | 1 | 82.714354 |
| Branch III only | Success | 0.053831 | 0.141911 | 122.004591 | 71.122321 | 2.500000 | 73.622321 | 1 | 1 | 83.622321 |
| Uniform I-III-II | Success | 0.006690 | 0.006872 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| Layered Branch I | Success | 0.007334 | 0.007377 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| Two entrance classes | Success | 0.006968 | 0.007163 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| First-feasible Branch I | Success | 0.006931 | 0.006971 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |
| Without prefixes | Success | 0.006977 | 0.007181 | 128.027862 | 67.442593 | 0.000000 | 67.442593 | 0 | 0 | 67.442593 |

### Case #99

[Scene input](benchmark/case_099.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 0.011031 | 0.028676 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |
| `HA*` | Success | 0.017750 | 0.017809 | 108.780517 | 66.547941 | 20.017724 | 86.565665 | 3 | 0 | 116.565665 |
| `CC-A*` | Success (incumbent) | 0.020119 | 0.270360 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |
| `BIAGT` | Success | 0.010579 | 0.010623 | 108.780517 | 66.547941 | 20.017724 | 86.565665 | 3 | 0 | 116.565665 |
| `RRT*-Connect` | Success | 0.010033 | 1.023227 | 108.755854 | 67.911717 | 29.526587 | 97.438304 | 4 | 1 | 137.438304 |
| `BiRRT-HC` | Success | 0.010296 | 1.014725 | 109.826487 | 73.569821 | 0.000000 | 73.569821 | 0 | 0 | 73.569821 |
| `CC-PRM` | Success | 0.011078 | 0.512097 | 110.866748 | 66.593994 | 0.000000 | 66.593994 | 0 | 0 | 66.593994 |
| `HA*+CG` | Success | 0.018087 | 2.352050 | 108.940735 | 70.427651 | 10.008862 | 80.436513 | 1 | 0 | 90.436513 |
| `HA*+LIOM` | Success | 0.017834 | 3.790927 | 108.800708 | 62.153629 | 4.993434 | 67.147063 | 0 | 0 | 67.147063 |
| `C-MINLP` | Success | 0.013305 | 3.098232 | 112.754336 | 59.805797 | 0.000000 | 59.805797 | 0 | 0 | 59.805797 |
| Uniform I-II-III | Success | 0.011185 | 0.029226 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |
| Branch I only | Success | 0.016199 | 0.037026 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |
| Branch II only | Search exhausted | — | 4.543925 | — | — | — | — | — | — | — |
| Branch III only | Success | 0.108853 | 0.351059 | 122.183914 | 72.556935 | 2.500000 | 75.056935 | 1 | 1 | 85.056935 |
| Uniform I-III-II | Success | 0.011376 | 0.032364 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |
| Layered Branch I | Success | 0.011360 | 0.011417 | 110.865784 | 68.381124 | 0.000000 | 68.381124 | 0 | 0 | 68.381124 |
| Two entrance classes | Success | 0.011693 | 0.031212 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |
| First-feasible Branch I | Success | 0.011071 | 0.011127 | 110.865784 | 68.381124 | 0.000000 | 68.381124 | 0 | 0 | 68.381124 |
| Without prefixes | Success | 0.010938 | 0.028613 | 112.930803 | 61.394401 | 0.000000 | 61.394401 | 0 | 0 | 61.394401 |

### Case #100

[Scene input](benchmark/case_100.json) · [Back to summary](#summary-results)

| Method / configuration | Outcome | First (s) | Plan (s) | Length (m) | Move (s) | Dwell (s) | Execution (s) | Stops | Cusps | J (s) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BRS` | Success | 3.487146 | 3.506705 | 120.541372 | 90.470403 | 5.000000 | 95.470403 | 2 | 2 | 115.470403 |
| `HA*` | Success | 0.237277 | 0.237850 | 121.569577 | 76.351004 | 39.035449 | 115.386453 | 5 | 1 | 165.386453 |
| `CC-A*` | Success (incumbent) | 2.476566 | 2.730697 | 94.182643 | 93.328883 | 2.500000 | 95.828883 | 1 | 1 | 105.828883 |
| `BIAGT` | Success | 0.009341 | 0.009384 | 128.330734 | 76.560342 | 35.211933 | 111.772275 | 6 | 2 | 171.772275 |
| `RRT*-Connect` | Success | 0.027342 | 0.931978 | 127.606215 | 109.488505 | 106.597484 | 216.085989 | 14 | 7 | 356.085989 |
| `BiRRT-HC` | Success | 0.028411 | 1.037315 | 126.633623 | 99.493088 | 24.022156 | 123.515243 | 3 | 3 | 153.515243 |
| `CC-PRM` | Success | 0.072993 | 0.575224 | 264.132059 | 157.486795 | 5.000000 | 162.486795 | 2 | 2 | 182.486795 |
| `HA*+CG` | Success | 0.239039 | 2.423882 | 121.569577 | 76.351004 | 39.035449 | 115.386453 | 5 | 1 | 165.386453 |
| `HA*+LIOM` | Success | 0.238542 | 3.566632 | 121.987227 | 74.010418 | 14.471036 | 88.481455 | 1 | 1 | 98.481455 |
| `C-MINLP` | Success | 2.869171 | 8.053345 | 128.956470 | 75.139614 | 30.526587 | 105.666201 | 6 | 1 | 165.666201 |
| Uniform I-II-III | Success | 3.716556 | 3.741763 | 120.541372 | 90.470403 | 5.000000 | 95.470403 | 2 | 2 | 115.470403 |
| Branch I only | Branch-I budget | — | 0.252948 | — | — | — | — | — | — | — |
| Branch II only | Search exhausted | — | 2.203230 | — | — | — | — | — | — | — |
| Branch III only | Search exhausted | — | 0.104143 | — | — | — | — | — | — | — |
| Uniform I-III-II | Success | 3.769250 | 3.792594 | 120.541372 | 90.470403 | 5.000000 | 95.470403 | 2 | 2 | 115.470403 |
| Layered Branch I | Success | 2.095826 | 2.116404 | 120.541372 | 90.470403 | 5.000000 | 95.470403 | 2 | 2 | 115.470403 |
| Two entrance classes | Success | 3.671536 | 3.694946 | 120.541372 | 90.470403 | 5.000000 | 95.470403 | 2 | 2 | 115.470403 |
| First-feasible Branch I | Success | 3.683274 | 3.706735 | 120.541372 | 90.470403 | 5.000000 | 95.470403 | 2 | 2 | 115.470403 |
| Without prefixes | Branch-I budget | — | 2.103967 | — | — | — | — | — | — | — |

<!-- END GENERATED CASE RESULTS -->

<!-- BEGIN GENERATED BRS GALLERY -->

## BRS trajectories: all 100 tasks

The images replay the same BRS records used in the tables above. `J = T_f + 10 N_s`. Click an image to enlarge it.

Blue paths show forward (solid) and reverse (dashed) travel; red squares mark gear changes. S/G denote the start/goal and arrows show vehicle heading. Pale outlines show sampled physical footprints. Brown dots are occupied map samples, gray bodies are parked obstacles, and pale pink denotes the exterior of the workspace hull. Axes are in metres; each scene is rigidly rotated and cropped to show its active region.

| | | | |
| :---: | :---: | :---: | :---: |
| <a href="docs/gallery/brs100/case_001.png"><img src="docs/gallery/brs100/case_001.png" alt="BRS Case #1; J = 79.72" width="200"></a><br>**Case #1** · J = 79.72 | <a href="docs/gallery/brs100/case_002.png"><img src="docs/gallery/brs100/case_002.png" alt="BRS Case #2; J = 79.11" width="200"></a><br>**Case #2** · J = 79.11 | <a href="docs/gallery/brs100/case_003.png"><img src="docs/gallery/brs100/case_003.png" alt="BRS Case #3; J = 28.24" width="200"></a><br>**Case #3** · J = 28.24 | <a href="docs/gallery/brs100/case_004.png"><img src="docs/gallery/brs100/case_004.png" alt="BRS Case #4; J = 65.82" width="200"></a><br>**Case #4** · J = 65.82 |
| <a href="docs/gallery/brs100/case_005.png"><img src="docs/gallery/brs100/case_005.png" alt="BRS Case #5; J = 66.47" width="200"></a><br>**Case #5** · J = 66.47 | <a href="docs/gallery/brs100/case_006.png"><img src="docs/gallery/brs100/case_006.png" alt="BRS Case #6; J = 68.18" width="200"></a><br>**Case #6** · J = 68.18 | <a href="docs/gallery/brs100/case_007.png"><img src="docs/gallery/brs100/case_007.png" alt="BRS Case #7; J = 51.22" width="200"></a><br>**Case #7** · J = 51.22 | <a href="docs/gallery/brs100/case_008.png"><img src="docs/gallery/brs100/case_008.png" alt="BRS Case #8; J = 73.56" width="200"></a><br>**Case #8** · J = 73.56 |
| <a href="docs/gallery/brs100/case_009.png"><img src="docs/gallery/brs100/case_009.png" alt="BRS Case #9; J = 46.58" width="200"></a><br>**Case #9** · J = 46.58 | <a href="docs/gallery/brs100/case_010.png"><img src="docs/gallery/brs100/case_010.png" alt="BRS Case #10; J = 64.48" width="200"></a><br>**Case #10** · J = 64.48 | <a href="docs/gallery/brs100/case_011.png"><img src="docs/gallery/brs100/case_011.png" alt="BRS Case #11; J = 39.27" width="200"></a><br>**Case #11** · J = 39.27 | <a href="docs/gallery/brs100/case_012.png"><img src="docs/gallery/brs100/case_012.png" alt="BRS Case #12; J = 63.23" width="200"></a><br>**Case #12** · J = 63.23 |
| <a href="docs/gallery/brs100/case_013.png"><img src="docs/gallery/brs100/case_013.png" alt="BRS Case #13; J = 84.99" width="200"></a><br>**Case #13** · J = 84.99 | <a href="docs/gallery/brs100/case_014.png"><img src="docs/gallery/brs100/case_014.png" alt="BRS Case #14; J = 29.31" width="200"></a><br>**Case #14** · J = 29.31 | <a href="docs/gallery/brs100/case_015.png"><img src="docs/gallery/brs100/case_015.png" alt="BRS Case #15; J = 61.10" width="200"></a><br>**Case #15** · J = 61.10 | <a href="docs/gallery/brs100/case_016.png"><img src="docs/gallery/brs100/case_016.png" alt="BRS Case #16; J = 74.18" width="200"></a><br>**Case #16** · J = 74.18 |
| <a href="docs/gallery/brs100/case_017.png"><img src="docs/gallery/brs100/case_017.png" alt="BRS Case #17; J = 62.61" width="200"></a><br>**Case #17** · J = 62.61 | <a href="docs/gallery/brs100/case_018.png"><img src="docs/gallery/brs100/case_018.png" alt="BRS Case #18; J = 86.36" width="200"></a><br>**Case #18** · J = 86.36 | <a href="docs/gallery/brs100/case_019.png"><img src="docs/gallery/brs100/case_019.png" alt="BRS Case #19; J = 82.34" width="200"></a><br>**Case #19** · J = 82.34 | <a href="docs/gallery/brs100/case_020.png"><img src="docs/gallery/brs100/case_020.png" alt="BRS Case #20; J = 54.46" width="200"></a><br>**Case #20** · J = 54.46 |
| <a href="docs/gallery/brs100/case_021.png"><img src="docs/gallery/brs100/case_021.png" alt="BRS Case #21; J = 28.25" width="200"></a><br>**Case #21** · J = 28.25 | <a href="docs/gallery/brs100/case_022.png"><img src="docs/gallery/brs100/case_022.png" alt="BRS Case #22; J = 97.76" width="200"></a><br>**Case #22** · J = 97.76 | <a href="docs/gallery/brs100/case_023.png"><img src="docs/gallery/brs100/case_023.png" alt="BRS Case #23; J = 28.33" width="200"></a><br>**Case #23** · J = 28.33 | <a href="docs/gallery/brs100/case_024.png"><img src="docs/gallery/brs100/case_024.png" alt="BRS Case #24; J = 76.11" width="200"></a><br>**Case #24** · J = 76.11 |
| <a href="docs/gallery/brs100/case_025.png"><img src="docs/gallery/brs100/case_025.png" alt="BRS Case #25; J = 55.14" width="200"></a><br>**Case #25** · J = 55.14 | <a href="docs/gallery/brs100/case_026.png"><img src="docs/gallery/brs100/case_026.png" alt="BRS Case #26; J = 88.79" width="200"></a><br>**Case #26** · J = 88.79 | <a href="docs/gallery/brs100/case_027.png"><img src="docs/gallery/brs100/case_027.png" alt="BRS Case #27; J = 89.01" width="200"></a><br>**Case #27** · J = 89.01 | <a href="docs/gallery/brs100/case_028.png"><img src="docs/gallery/brs100/case_028.png" alt="BRS Case #28; J = 64.21" width="200"></a><br>**Case #28** · J = 64.21 |
| <a href="docs/gallery/brs100/case_029.png"><img src="docs/gallery/brs100/case_029.png" alt="BRS Case #29; J = 56.46" width="200"></a><br>**Case #29** · J = 56.46 | <a href="docs/gallery/brs100/case_030.png"><img src="docs/gallery/brs100/case_030.png" alt="BRS Case #30; J = 135.53" width="200"></a><br>**Case #30** · J = 135.53 | <a href="docs/gallery/brs100/case_031.png"><img src="docs/gallery/brs100/case_031.png" alt="BRS Case #31; J = 77.31" width="200"></a><br>**Case #31** · J = 77.31 | <a href="docs/gallery/brs100/case_032.png"><img src="docs/gallery/brs100/case_032.png" alt="BRS Case #32; J = 82.12" width="200"></a><br>**Case #32** · J = 82.12 |
| <a href="docs/gallery/brs100/case_033.png"><img src="docs/gallery/brs100/case_033.png" alt="BRS Case #33; J = 83.99" width="200"></a><br>**Case #33** · J = 83.99 | <a href="docs/gallery/brs100/case_034.png"><img src="docs/gallery/brs100/case_034.png" alt="BRS Case #34; J = 30.52" width="200"></a><br>**Case #34** · J = 30.52 | <a href="docs/gallery/brs100/case_035.png"><img src="docs/gallery/brs100/case_035.png" alt="BRS Case #35; J = 81.35" width="200"></a><br>**Case #35** · J = 81.35 | <a href="docs/gallery/brs100/case_036.png"><img src="docs/gallery/brs100/case_036.png" alt="BRS Case #36; J = 45.82" width="200"></a><br>**Case #36** · J = 45.82 |
| <a href="docs/gallery/brs100/case_037.png"><img src="docs/gallery/brs100/case_037.png" alt="BRS Case #37; J = 55.07" width="200"></a><br>**Case #37** · J = 55.07 | <a href="docs/gallery/brs100/case_038.png"><img src="docs/gallery/brs100/case_038.png" alt="BRS Case #38; J = 56.49" width="200"></a><br>**Case #38** · J = 56.49 | <a href="docs/gallery/brs100/case_039.png"><img src="docs/gallery/brs100/case_039.png" alt="BRS Case #39; J = 60.61" width="200"></a><br>**Case #39** · J = 60.61 | <a href="docs/gallery/brs100/case_040.png"><img src="docs/gallery/brs100/case_040.png" alt="BRS Case #40; J = 82.14" width="200"></a><br>**Case #40** · J = 82.14 |
| <a href="docs/gallery/brs100/case_041.png"><img src="docs/gallery/brs100/case_041.png" alt="BRS Case #41; J = 61.54" width="200"></a><br>**Case #41** · J = 61.54 | <a href="docs/gallery/brs100/case_042.png"><img src="docs/gallery/brs100/case_042.png" alt="BRS Case #42; J = 59.11" width="200"></a><br>**Case #42** · J = 59.11 | <a href="docs/gallery/brs100/case_043.png"><img src="docs/gallery/brs100/case_043.png" alt="BRS Case #43; J = 82.29" width="200"></a><br>**Case #43** · J = 82.29 | <a href="docs/gallery/brs100/case_044.png"><img src="docs/gallery/brs100/case_044.png" alt="BRS Case #44; J = 80.15" width="200"></a><br>**Case #44** · J = 80.15 |
| <a href="docs/gallery/brs100/case_045.png"><img src="docs/gallery/brs100/case_045.png" alt="BRS Case #45; J = 46.08" width="200"></a><br>**Case #45** · J = 46.08 | <a href="docs/gallery/brs100/case_046.png"><img src="docs/gallery/brs100/case_046.png" alt="BRS Case #46; J = 84.69" width="200"></a><br>**Case #46** · J = 84.69 | <a href="docs/gallery/brs100/case_047.png"><img src="docs/gallery/brs100/case_047.png" alt="BRS Case #47; J = 87.85" width="200"></a><br>**Case #47** · J = 87.85 | <a href="docs/gallery/brs100/case_048.png"><img src="docs/gallery/brs100/case_048.png" alt="BRS Case #48; J = 62.05" width="200"></a><br>**Case #48** · J = 62.05 |
| <a href="docs/gallery/brs100/case_049.png"><img src="docs/gallery/brs100/case_049.png" alt="BRS Case #49; J = 82.12" width="200"></a><br>**Case #49** · J = 82.12 | <a href="docs/gallery/brs100/case_050.png"><img src="docs/gallery/brs100/case_050.png" alt="BRS Case #50; J = 66.20" width="200"></a><br>**Case #50** · J = 66.20 | <a href="docs/gallery/brs100/case_051.png"><img src="docs/gallery/brs100/case_051.png" alt="BRS Case #51; J = 81.83" width="200"></a><br>**Case #51** · J = 81.83 | <a href="docs/gallery/brs100/case_052.png"><img src="docs/gallery/brs100/case_052.png" alt="BRS Case #52; J = 88.11" width="200"></a><br>**Case #52** · J = 88.11 |
| <a href="docs/gallery/brs100/case_053.png"><img src="docs/gallery/brs100/case_053.png" alt="BRS Case #53; J = 66.47" width="200"></a><br>**Case #53** · J = 66.47 | <a href="docs/gallery/brs100/case_054.png"><img src="docs/gallery/brs100/case_054.png" alt="BRS Case #54; J = 55.10" width="200"></a><br>**Case #54** · J = 55.10 | <a href="docs/gallery/brs100/case_055.png"><img src="docs/gallery/brs100/case_055.png" alt="BRS Case #55; J = 65.71" width="200"></a><br>**Case #55** · J = 65.71 | <a href="docs/gallery/brs100/case_056.png"><img src="docs/gallery/brs100/case_056.png" alt="BRS Case #56; J = 110.04" width="200"></a><br>**Case #56** · J = 110.04 |
| <a href="docs/gallery/brs100/case_057.png"><img src="docs/gallery/brs100/case_057.png" alt="BRS Case #57; J = 72.75" width="200"></a><br>**Case #57** · J = 72.75 | <a href="docs/gallery/brs100/case_058.png"><img src="docs/gallery/brs100/case_058.png" alt="BRS Case #58; J = 57.09" width="200"></a><br>**Case #58** · J = 57.09 | <a href="docs/gallery/brs100/case_059.png"><img src="docs/gallery/brs100/case_059.png" alt="BRS Case #59; J = 56.33" width="200"></a><br>**Case #59** · J = 56.33 | <a href="docs/gallery/brs100/case_060.png"><img src="docs/gallery/brs100/case_060.png" alt="BRS Case #60; J = 63.38" width="200"></a><br>**Case #60** · J = 63.38 |
| <a href="docs/gallery/brs100/case_061.png"><img src="docs/gallery/brs100/case_061.png" alt="BRS Case #61; J = 79.77" width="200"></a><br>**Case #61** · J = 79.77 | <a href="docs/gallery/brs100/case_062.png"><img src="docs/gallery/brs100/case_062.png" alt="BRS Case #62; J = 45.82" width="200"></a><br>**Case #62** · J = 45.82 | <a href="docs/gallery/brs100/case_063.png"><img src="docs/gallery/brs100/case_063.png" alt="BRS Case #63; J = 28.32" width="200"></a><br>**Case #63** · J = 28.32 | <a href="docs/gallery/brs100/case_064.png"><img src="docs/gallery/brs100/case_064.png" alt="BRS Case #64; J = 97.28" width="200"></a><br>**Case #64** · J = 97.28 |
| <a href="docs/gallery/brs100/case_065.png"><img src="docs/gallery/brs100/case_065.png" alt="BRS Case #65; J = 80.87" width="200"></a><br>**Case #65** · J = 80.87 | <a href="docs/gallery/brs100/case_066.png"><img src="docs/gallery/brs100/case_066.png" alt="BRS Case #66; J = 64.13" width="200"></a><br>**Case #66** · J = 64.13 | <a href="docs/gallery/brs100/case_067.png"><img src="docs/gallery/brs100/case_067.png" alt="BRS Case #67; J = 54.06" width="200"></a><br>**Case #67** · J = 54.06 | <a href="docs/gallery/brs100/case_068.png"><img src="docs/gallery/brs100/case_068.png" alt="BRS Case #68; J = 62.39" width="200"></a><br>**Case #68** · J = 62.39 |
| <a href="docs/gallery/brs100/case_069.png"><img src="docs/gallery/brs100/case_069.png" alt="BRS Case #69; J = 72.75" width="200"></a><br>**Case #69** · J = 72.75 | <a href="docs/gallery/brs100/case_070.png"><img src="docs/gallery/brs100/case_070.png" alt="BRS Case #70; J = 80.94" width="200"></a><br>**Case #70** · J = 80.94 | <a href="docs/gallery/brs100/case_071.png"><img src="docs/gallery/brs100/case_071.png" alt="BRS Case #71; J = 60.90" width="200"></a><br>**Case #71** · J = 60.90 | <a href="docs/gallery/brs100/case_072.png"><img src="docs/gallery/brs100/case_072.png" alt="BRS Case #72; J = 81.66" width="200"></a><br>**Case #72** · J = 81.66 |
| <a href="docs/gallery/brs100/case_073.png"><img src="docs/gallery/brs100/case_073.png" alt="BRS Case #73; J = 78.82" width="200"></a><br>**Case #73** · J = 78.82 | <a href="docs/gallery/brs100/case_074.png"><img src="docs/gallery/brs100/case_074.png" alt="BRS Case #74; J = 40.03" width="200"></a><br>**Case #74** · J = 40.03 | <a href="docs/gallery/brs100/case_075.png"><img src="docs/gallery/brs100/case_075.png" alt="BRS Case #75; J = 80.45" width="200"></a><br>**Case #75** · J = 80.45 | <a href="docs/gallery/brs100/case_076.png"><img src="docs/gallery/brs100/case_076.png" alt="BRS Case #76; J = 64.10" width="200"></a><br>**Case #76** · J = 64.10 |
| <a href="docs/gallery/brs100/case_077.png"><img src="docs/gallery/brs100/case_077.png" alt="BRS Case #77; J = 111.21" width="200"></a><br>**Case #77** · J = 111.21 | <a href="docs/gallery/brs100/case_078.png"><img src="docs/gallery/brs100/case_078.png" alt="BRS Case #78; J = 70.70" width="200"></a><br>**Case #78** · J = 70.70 | <a href="docs/gallery/brs100/case_079.png"><img src="docs/gallery/brs100/case_079.png" alt="BRS Case #79; J = 60.05" width="200"></a><br>**Case #79** · J = 60.05 | <a href="docs/gallery/brs100/case_080.png"><img src="docs/gallery/brs100/case_080.png" alt="BRS Case #80; J = 40.11" width="200"></a><br>**Case #80** · J = 40.11 |
| <a href="docs/gallery/brs100/case_081.png"><img src="docs/gallery/brs100/case_081.png" alt="BRS Case #81; J = 149.44" width="200"></a><br>**Case #81** · J = 149.44 | <a href="docs/gallery/brs100/case_082.png"><img src="docs/gallery/brs100/case_082.png" alt="BRS Case #82; J = 66.79" width="200"></a><br>**Case #82** · J = 66.79 | <a href="docs/gallery/brs100/case_083.png"><img src="docs/gallery/brs100/case_083.png" alt="BRS Case #83; J = 58.63" width="200"></a><br>**Case #83** · J = 58.63 | <a href="docs/gallery/brs100/case_084.png"><img src="docs/gallery/brs100/case_084.png" alt="BRS Case #84; J = 120.47" width="200"></a><br>**Case #84** · J = 120.47 |
| <a href="docs/gallery/brs100/case_085.png"><img src="docs/gallery/brs100/case_085.png" alt="BRS Case #85; J = 44.21" width="200"></a><br>**Case #85** · J = 44.21 | <a href="docs/gallery/brs100/case_086.png"><img src="docs/gallery/brs100/case_086.png" alt="BRS Case #86; J = 72.36" width="200"></a><br>**Case #86** · J = 72.36 | <a href="docs/gallery/brs100/case_087.png"><img src="docs/gallery/brs100/case_087.png" alt="BRS Case #87; J = 65.71" width="200"></a><br>**Case #87** · J = 65.71 | <a href="docs/gallery/brs100/case_088.png"><img src="docs/gallery/brs100/case_088.png" alt="BRS Case #88; J = 66.15" width="200"></a><br>**Case #88** · J = 66.15 |
| <a href="docs/gallery/brs100/case_089.png"><img src="docs/gallery/brs100/case_089.png" alt="BRS Case #89; J = 51.23" width="200"></a><br>**Case #89** · J = 51.23 | <a href="docs/gallery/brs100/case_090.png"><img src="docs/gallery/brs100/case_090.png" alt="BRS Case #90; J = 66.37" width="200"></a><br>**Case #90** · J = 66.37 | <a href="docs/gallery/brs100/case_091.png"><img src="docs/gallery/brs100/case_091.png" alt="BRS Case #91; J = 80.04" width="200"></a><br>**Case #91** · J = 80.04 | <a href="docs/gallery/brs100/case_092.png"><img src="docs/gallery/brs100/case_092.png" alt="BRS Case #92; J = 77.34" width="200"></a><br>**Case #92** · J = 77.34 |
| <a href="docs/gallery/brs100/case_093.png"><img src="docs/gallery/brs100/case_093.png" alt="BRS Case #93; J = 52.94" width="200"></a><br>**Case #93** · J = 52.94 | <a href="docs/gallery/brs100/case_094.png"><img src="docs/gallery/brs100/case_094.png" alt="BRS Case #94; J = 89.54" width="200"></a><br>**Case #94** · J = 89.54 | <a href="docs/gallery/brs100/case_095.png"><img src="docs/gallery/brs100/case_095.png" alt="BRS Case #95; J = 80.85" width="200"></a><br>**Case #95** · J = 80.85 | <a href="docs/gallery/brs100/case_096.png"><img src="docs/gallery/brs100/case_096.png" alt="BRS Case #96; J = 82.09" width="200"></a><br>**Case #96** · J = 82.09 |
| <a href="docs/gallery/brs100/case_097.png"><img src="docs/gallery/brs100/case_097.png" alt="BRS Case #97; J = 86.42" width="200"></a><br>**Case #97** · J = 86.42 | <a href="docs/gallery/brs100/case_098.png"><img src="docs/gallery/brs100/case_098.png" alt="BRS Case #98; J = 67.44" width="200"></a><br>**Case #98** · J = 67.44 | <a href="docs/gallery/brs100/case_099.png"><img src="docs/gallery/brs100/case_099.png" alt="BRS Case #99; J = 61.39" width="200"></a><br>**Case #99** · J = 61.39 | <a href="docs/gallery/brs100/case_100.png"><img src="docs/gallery/brs100/case_100.png" alt="BRS Case #100; J = 115.47" width="200"></a><br>**Case #100** · J = 115.47 |

[Gallery source and checksums](docs/gallery/brs100/manifest.json) · [Reproduction script](tools/render_brs_gallery.py)
<!-- END GENERATED BRS GALLERY -->
