# Planner mechanisms

## Common task and evaluator

Every planner uses the same rear-axle state, 10.4 m by 4.9 m body, 6.22 m wheelbase, 15 m minimum radius, and 0.5 m directional planning buffers. Start and goal are stationary. The terminal approach is a zero-curvature reverse straight with the scene's prescribed length. The common connector, sampled-footprint checker, deadline, and execution evaluator operate on complete trajectories.

A path piece is a traveled length, initial/final steering curvature, and gear. Continuous-curvature turns ramp from zero curvature and back. Near-zero turns use a diminishing sharpness scale. Special tangent roots retain their values, and every connector undergoes an integrated endpoint check.

The collision checker uses the supplied occupied samples and their workspace hull. A between-sample motion-cover allowance is separate from the body buffer. A 0.04 m planning check is followed by the recorded 0.02 m validation audit. The execution model limits speed, acceleration, braking, lateral acceleration, and steering rate. A direction change or retained same-direction curvature jump creates one internal stop. Concurrent steering and shifting use the larger duration plus settling time.

## BRS

The absolute wrapped start–goal heading difference selects three entrance classes. All classes attempt reverse-only direct closure. If it fails, small angles (at most 45 degrees) permit 0.25 seconds of reverse-only continuous-curvature state expansion; medium angles (up to 135 degrees) permit 0.10 seconds; large angles proceed without that expansion. All allowances share the complete-query deadline.

Branch I fixes every moving primitive to reverse and every node interface to zero curvature. Its lengths are 4, 8, and 12 m, with peak-curvature fractions -1, -0.5, 0, 0.5, and 1. A weighted geometric distance and obstacle-aware grid estimate guide the pose queue. At the first successful closure, at most three feasible complete candidates are timed, and the lowest complete cost is returned.

After Branch I fails, Branch II constructs goal-side reverse-entry fans and Branch III constructs start-side forward fans, in that order at each sampling level. Complete paths contain one local forward-to-reverse cusp. Geometric lower bounds order fan processing. A successful construction compares at most 30 feasible candidates within 0.5 seconds after its first solution and retains its lowest complete cost. It returns before opening another branch.

When all local constructions fail, breadth-first prefixes use forward/reverse gear, left/right turns, and 4/8/12 m lengths. Depth, tested-state, and cusp caps are 2, 128, and 3. Each child recomputes its entrance class and invokes the same local solver, keeping the original goal and complete retained prefix in all checks and cost evaluation.

The finite candidate sets and bounded search determine what is examined. Incumbent preservation concerns candidates actually evaluated; no continuous-space global-optimality or completeness claim is attached to these records.

## External planners

The base search is `hybrid A* search (HA*)`.

- **`HA*`** (`HA`): pose search with Reeds–Shepp terminal connection and geometric search cost.
- **`CC-A*`**: bidirectional-gear continuous-curvature pose search with a bounded complete-candidate improvement period.
- **BIAGT**: bidirectional mode-prioritized tree search; the proximity threshold for tree scheduling and the analytic connection radius are separate.
- **`RRT*-Connect`**: two rewiring sampling trees with Reeds–Shepp steering and bounded incumbent improvement.
- **BiRRT-HC**: two sampling trees using hybrid-curvature steering, including the correct zero-curvature interfaces.
- **CC-PRM**: a directed sampled roadmap with continuous-curvature connections and validated whole-path scoring.
- **`HA*+CG`**: the shared `HA*` front end followed by nonlinear conjugate-gradient geometric refinement and curvature-constrained lifting.
- **`HA*+LIOM`**: the same `HA*` front end followed by a spatial-domain iterative corridor/soft-dynamics optimization adaptation.
- **C-MINLP**: generalized `HA*` search followed by spatial hard-dynamics constrained optimization with the chosen maneuver modes fixed.

The two optimization adapters use exact piece integration, common terminal conditions, whole-body validation, and common output timing. They adapt the published strategies to the fixed benchmark task; source-specific formulations and implementation details are recorded in `results/evidence/implementation`.

`HA*`, `HA*+CG`, and `HA*+LIOM` use identical shared `HA*` settings and identical per-task front-end paths in the recorded comparison. All task-wide settings are in `config/formal_settings.json`; scene IDs do not select parameters.

## Nine internal ablations

The configurations are uniform I–II–III, Branch I only, Branch II only, Branch III only, uniform I–III–II, layered Branch I, two entrance classes, first-feasible Branch I, and without prefixes. Their command arguments are in `config/ablations.json`. All three single-branch ablations disable prefixes and recursion. The layered module remains in the source solely for that declared ablation.

## Sources

Continuous-curvature steering follows Fraichard and Scheuer (2004), with the HC implementation from Banzhaf et al. (2017). The sampling and CG adapters reference [CommonParking](https://github.com/libai1943/CommonParking). LIOM references [ParkingMotionPlanningTITS21](https://github.com/libai1943/ParkingMotionPlanningTITS21), DOI 10.1109/TITS.2021.3109011. C-MINLP references [C-MINLP2023](https://github.com/libai1943/C-MINLP2023), DOI 10.1109/TIV.2022.3214777. Original code notices and applicable licenses are retained separately.
