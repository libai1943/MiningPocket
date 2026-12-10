# Build and runtime dependencies

## Native framework

The released measured implementation is Windows x86-64 C++17. CMake 3.18+ and an optimizing C++17 compiler build all ten methods. The measurement compiler, flags, source hashes, and executable hash are recorded in `results/evidence/external/manifest.json`. Build with `cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release`, followed by `cmake --build native/build --config Release`.

The bundled libraries are nlohmann/json (MIT) and the HC/CC steering sources listed in `THIRD_PARTY_NOTICES.md`. No Eigen, CppAD, ROS, MATLAB, or proprietary planning toolbox is required. Optimization derivatives are implemented in the supplied C++ source.

## Ipopt for `HA*+LIOM` and C-MINLP

`native/src/external_optimization.cpp` loads Ipopt through its C ABI using the Windows loader. It expects `libipopt-3.dll` and that DLL's native dependencies. The recorded experiments select the `ma27` linear solver and a limited-memory Hessian.

Supply an Ipopt distribution and HSL/MA27 implementation that you are licensed to use. Runtime binaries from the measurement machine are not included. Their recorded fingerprints are available in `results/evidence/external/final_audit.json`. Consult the Ipopt and HSL providers for their applicable terms:

- https://coin-or.github.io/Ipopt/
- https://www.hsl.rl.ac.uk/

For the documented single-configuration build, the default directory is `native/runtime/ipopt`. Alternatively:

```text
python tools/configure_ipopt.py --runtime D:/your/licensed/ipopt --out config/local_settings.json
native/build/comparison.exe run . --case 1 --method HA+LIOM --settings config/local_settings.json
```

The helper changes only runtime location in a copy of the formal settings. Its optional `--linear-solver` argument makes an alternative selection explicit. A different solver or build does not reproduce the archived runtime measurements. Missing or incompatible optimizer dependencies raise an error; they are not reported as optimizer successes.

The remaining eight planners do not load Ipopt. The full executable nevertheless uses Windows-specific loader code, so it is not represented as a platform-independent build.

## Python tools

Verification, metric aggregation, runtime-path configuration, and internal-source reconstruction use Python 3's standard library. The optional sequential-study runner additionally uses `psutil` for CPU affinity and process-load records. Plotting is not required for reproduction of the tabulated statistics.

## Measured ablation build

The measured internal experiment used the same BRS, curve, collision, and evaluation sources. Its original entry point, header, and general-purpose comparison-search file are retained as a minimal overlay under `repro/internal_overlay`. Run `python tools/materialize_internal.py --out build/internal_source` to reconstruct its source tree with verified hashes. This command writes source files only. The generated CMake project builds the internal executable; run it against the common repository root to use the original 100 tasks.
