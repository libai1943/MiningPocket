# MiningPocket

Code and reproducibility data for **BRS: Branching and Recursive Sampling for Motion Planning of Autonomous Mining Trucks in Narrow Unstructured Loading Pockets**.

The C++17 framework provides BRS, nine comparison planners, nine BRS ablations, the fixed Cases #1–#100, and a common trajectory evaluator. Planning does not require MATLAB, MATLAB Engine, MATLAB Runtime, or Navigation Toolbox.

## Recorded study

[results/publication/queries.jsonl](results/publication/queries.jsonl) is the authoritative 1,900-query dataset:

- 100 BRS queries, used as the single reference throughout;
- 900 queries for nine external planners;
- 900 queries for nine internal ablations.

Each query retains its success or failure, planning time, first complete feasible time, and diagnostics. Successful records include the complete piecewise-curvature path and its execution time, stops, cusps, and cost. There are no additional benchmark tasks or extended-time results in this dataset.

The external planners are `hybrid A* search (HA*)`, `CC-A*`, BIAGT, `RRT*-Connect`, BiRRT-HC, CC-PRM, `HA*+CG`, `HA*+LIOM`, and C-MINLP. Machine keys remain `HA`, `HA+CG`, and `HA+LIOM`; [config/display_names.json](config/display_names.json) defines the display names.

BRS solves all 100 tasks. The ten-method common-success set has 91 tasks. Quality comparisons use that common set, while success rates and absolute planning-time statistics use all 100 attempts. Best-result counts are computed per task among successful methods, including ties. These are best tested results, not certificates of global optimality.

## Verify the supplied records without running planners

Python 3 and its standard library are sufficient:

```text
python tools/verify_release.py
python tools/recompute_metrics.py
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
