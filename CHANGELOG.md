# Changelog

All notable changes to `sim` are recorded here. Versions before 1.0 may change APIs without
backward compatibility.

## 0.43.0 - 2027-01-01

### Added

- Matrix-free and adaptive-preconditioned BDF2 paths in `src/stiff.blood`, `src/segments.blood`
  and `src/events.blood`: `bdf2_jf`/`bdf2_ap` with matching `_each`, `_times`, `_segments` and
  `_event` drivers. They reuse the adaptive variable-step BDF2 algorithm, backward-Euler
  startup, Richardson local error control and cubic Hermite `Ros23Dense` output with BiCGSTAB
  solves of `(I - beta J) delta = residual` using `InnerProduct.jvp`; `bdf2_ap` prepares one
  `AdaptivePreconditioner<M>` factor per solve and reuses it across that solve's Newton
  iterations. Exact `nfev` counts every Krylov and `prepare` evaluation.
- 6 new tests in `src/tests/bdf2_mf_tests.blood` (260 total) covering stiff scalar accuracy and
  parity, L-stability, backward/zero-span/exhaustion behavior, observers, requested-time
  validation, contiguous Hermite segments, terminal events, custom
  `InnerProduct`/`AdaptivePreconditioner` states with exact call counts, and zero allocation.

## 0.42.0 - 2027-01-01

### Added

- Adaptive variable-step BDF2 stiff solver in `src/stiff.blood`: `bdf2`, `bdf2_each` and
  `bdf2_times`; plus `bdf2_segments` in `src/segments.blood` and `bdf2_event` in
  `src/events.blood`. The solver is L-stable second-order backward differentiation on
  `S: Implicit<M>`: backward Euler starts the history, variable-step BDF2 uses simplified
  Newton with one `Implicit<M>` factor per full/half solve, and Richardson comparison of the
  full step with two half steps supplies the local error estimate (controller exponent `-1/3`,
  `-1/2` on the startup step). Accepted steps expose cubic Hermite `Ros23Dense` output for
  observers, sampling, segments and terminal events with forward/backward runs, zero spans,
  exhaustion, exact `nfev` and zero allocation.
- 5 new tests in `src/tests/bdf2_tests.blood` (254 total) covering stiff linear/nonlinear
  problems, L-stability, exact call counts, backward runs, zero spans, exhaustion, dense
  sampling, segments, terminal events and zero allocation.

## 0.41.0 - 2027-01-01

### Added

- Multi-event hybrid drivers for all six Rodas4/Rodas5 paths in `src/hybrid.blood`:
  `rodas4_hybrid2`/`rodas4_hybrid3`, `rodas4_jf_hybrid2`/`rodas4_jf_hybrid3`,
  `rodas4_ap_hybrid2`/`rodas4_ap_hybrid3`, `rodas5_hybrid2`/`rodas5_hybrid3`,
  `rodas5_jf_hybrid2`/`rodas5_jf_hybrid3` and `rodas5_ap_hybrid2`/`rodas5_ap_hybrid3`. They
  provide two/three named events per accepted step on cubic Hermite `Ros23Dense` output with
  independent per-event directions and root-at-start probes, earliest-hit selection with
  lower-index ties, `(index, EventHit)` callbacks and `last_event`, Continue/Stop/Reset,
  backward runs, exact `nfev` and parity with the plain drivers when no event fires.
- 5 new tests in `src/tests/stiff_rodas_multi_hybrid_tests.blood` (249 total) covering Rodas4
  and Rodas5 two/three-event selection and direction filtering, ties, backward runs, Reset and
  no-crossing `nfev` parity with the plain drivers across all six paths, zero spans and zero
  allocation.

## 0.40.0 - 2027-01-01

### Added

- Multi-event stiff hybrids for all three ROS23 paths: `ros23_hybrid2`/`ros23_hybrid3`,
  `ros23_jf_hybrid2`/`ros23_jf_hybrid3` and `ros23_ap_hybrid2`/`ros23_ap_hybrid3` in
  `src/hybrid.blood`. They evaluate two or three named event functions per accepted step on
  cubic Hermite `Ros23Dense` output with independent per-event `Direction` and root-at-start
  probe state, earliest-hit selection in integration order with lower-index ties, `(index,
  EventHit)` callbacks and `last_event` tracking, Continue/Stop/Reset support, backward runs,
  exact `nfev` (no extra field calls for interior crossings, `+1` per Reset) and parity with
  the plain drivers when no event fires.
- 4 new tests in `src/tests/stiff_multi_hybrid_tests.blood` (244 total) covering two/three-event
  selection and direction filtering, ties, backward runs, Reset and no-crossing `nfev` parity
  across direct/matrix-free/adaptive-preconditioned paths, zero spans and zero allocation.

## 0.39.0 - 2027-01-01

### Added

- Matrix-free Rodas4/Rodas5 observability surface: `rodas4_jf_each`, `rodas4_jf_times`,
  `rodas4_jf_segments`, `rodas4_jf_event`, `rodas4_jf_hybrid`, `rodas4_ap_each`,
  `rodas4_ap_times`, `rodas4_ap_segments`, `rodas4_ap_event`, `rodas4_ap_hybrid`,
  `rodas5_jf_each`, `rodas5_jf_times`, `rodas5_jf_segments`, `rodas5_jf_event`,
  `rodas5_jf_hybrid`, `rodas5_ap_each`, `rodas5_ap_times`, `rodas5_ap_segments`,
  `rodas5_ap_event` and `rodas5_ap_hybrid` in `src/stiff.blood`, `src/segments.blood`,
  `src/events.blood` and `src/hybrid.blood`. They reuse the cubic Hermite `Ros23Dense`
  contracts with exact driver parity, exact `nfev` (including every Krylov and `prepare` call),
  backward runs, `std.Malformed { at }` requested-time validation, event/root location and
  hybrid callbacks with no extra field calls.
- 6 new tests in `src/tests/stiff_mf_surface_tests.blood` (240 total) covering `_each`/`_times`
  parity and validation for both matrix-free paths and both solver orders, dense segments,
  terminal events, Continue/Stop/Reset hybrids, custom `InnerProduct`/
  `AdaptivePreconditioner<M>` states across all 20 drivers, and zero allocation.

## 0.38.0 - 2027-01-01

### Added

- Sixth-order symplectic composition: `yoshida6_step` in `src/mechanics.blood`, composing seven
  velocity-Verlet substeps with Yoshida's symmetric coefficients (`sum w = 1`, middle substeps
  negative), symplectic, time-reversible, sixth-order and allocation-free with seven acceleration
  evaluations per step. Verified sixth-order convergence (~64x error drop per halving), exact
  time reversibility and much smaller Kepler energy drift than `velocity_verlet_step`.
- 3 new tests in `src/tests/mechanics_tests.blood` (234 total), `bench_yoshida6_orbit` in
  `src/bench.blood`, README/AGENTS/ARCHITECTURE/COMPARISON/ROADMAP updates; SIM-036 opened for
  matrix-free stiff observability.

## 0.37.0 - 2027-01-01

### Changed

- Added four stiff benchmarks (`bench_ros23_prothero`, `bench_ros23_jf_prothero`,
  `bench_rodas4_prothero`, `bench_rodas5_prothero`) to `src/bench.blood` and recorded an 11-benchmark
  baseline (`docs/benchmarks/baseline-windows-x86_64-2027-01-01.json`) with medians, p95, peak RSS
  and zero-allocation counters on Blood `0.0.30`. `docs/BENCHMARKS.md` documents the stiff
  comparison (Rodas5 is ~8.6x faster than ROS23 on Prothero-Robinson at `rtol = 1e-6`) and the
  updated compare workflow; SIM-035 opened for higher-order symplectic mechanics.

## 0.36.0 - 2027-01-01

### Added

- Matrix-free fifth-order Rodas5: `rodas5_jf_step`, `rodas5_jf` (BiCGSTAB with
  `InnerProduct.jvp`) and `rodas5_ap_step`, `rodas5_ap` (one `AdaptivePreconditioner<M>` factor
  per attempt reused by all eight stage solves) in `src/stiff.blood`. Shares the eight-stage
  Rodas5 coefficients, `k8` error control, cubic Hermite dense output, FSAL `f_end` and exact
  `nfev` accounting, with first-class support for custom `InnerProduct` states.
- 4 new tests in `src/tests/rodas5_mf_tests.blood` (231 total) covering direct/step parity,
  fifth-order convergence, L-stability, exact call counts, custom two-component stiff state,
  backward runs, zero span, exhaustion and zero allocation; docs updated; SIM-034 opened for
  stiff benchmarks and performance documentation.

## 0.35.0 - 2027-01-01

### Added

- Completed the Rodas5 surface: `rodas5_each`, `rodas5_times` in `src/stiff.blood`,
  `rodas5_segments` in `src/segments.blood`, `rodas5_event` in `src/events.blood` and
  `rodas5_hybrid` in `src/hybrid.blood`. All reuse the cubic Hermite `Ros23Dense` interpolant,
  shared validation and `nfev` accounting with no extra field evaluations on accepted steps,
  forward/backward runs and `std.Malformed { at }` time validation.
- 4 new tests in `src/tests/rodas5_surface_tests.blood` (227 total) covering observer/time
  sampling parity, contiguous signed segments, dense event direction/backward/t0 suppression,
  hybrid Continue/Stop/Reset dispatch and zero allocation; docs updated; SIM-033 opened for
  matrix-free Rodas5.

## 0.34.0 - 2027-01-01

### Added

- Fifth-order L-stable Rodas5 Rosenbrock method: `RODAS5_GAMMA`, `rodas5_step` and `rodas5` in
  `src/stiff.blood` (Di Marzo 1993; Hairer & Wanner, *Solving ODEs II*; coefficients match
  OrdinaryDiffEq.jl's `Rodas5Tableau`). Eight stages share one `Implicit<M>` factor of
  `W = I - dt * 0.19 * J` per attempt, with the embedded `k8` error estimate (`-1/5` exponent),
  cubic Hermite `Ros23Dense` output and FSAL `f_end`. Verified fifth-order convergence,
  L-stability, exact `nfev`, backward runs, zero span, exhaustion and zero allocation.
- 4 new tests in `src/tests/rodas5_tests.blood` (223 total); docs updated; SIM-032 opened for
  Rodas5 observability and events.

## 0.33.0 - 2027-01-01

### Added

- Matrix-free fourth-order Rodas4: `rodas4_jf_step`, `rodas4_jf` (BiCGSTAB with
  `InnerProduct.jvp`) and `rodas4_ap_step`, `rodas4_ap` (one `AdaptivePreconditioner<M>` factor
  per attempt reused by all six stage solves) in `src/stiff.blood`. All four Rodas4 paths
  share the same stage coefficients, `k6` error control and cubic Hermite `Ros23Dense` output,
  with exact `nfev` accounting and no extra field calls on the adaptive path's Krylov iterations.
- 4 new tests in `src/tests/rodas4_mf_tests.blood` (219 total) covering direct/matrix-free
  step parity, fourth-order convergence, L-stability, exact call counts, custom two-component
  `InnerProduct`/`AdaptivePreconditioner` state, backward runs, zero span, exhaustion and zero
  allocation; docs updated; SIM-031 opened for Radau IIA.

## 0.32.0 - 2027-01-01

### Added

- Stiff hybrid Continue/Stop/Reset callbacks: `ros23_hybrid`, `ros23_jf_hybrid`,
  `ros23_ap_hybrid` in `src/hybrid.blood` and `rodas4_hybrid` in `src/hybrid.blood` reuse
  `EventAction<S>`/`HybridReport<S>`, `Direction`, `EventOptions` (including `probe`) and cubic
  Hermite `Ros23Dense` output, with root-at-start probing after `Reset`, signed `Reset` step
  caps, forward/backward runs, no extra field calls for interior crossings, `+1` derivative
  evaluation on `Reset`, and exact `nfev`.
- 4 new tests in `src/tests/stiff_hybrid_tests.blood` (215 total) covering all four drivers,
  dense Stop accuracy, Continue and repeated Reset impacts, direction filtering, backward
  crossings, zero span, no-crossing parity and zero allocation; docs updated; SIM-030 opened
  for matrix-free Rodas4.

## 0.31.0 - 2027-01-01

### Added

- Dense-output segments for all four stiff drivers: `ros23_segments`, `ros23_jf_segments`,
  `ros23_ap_segments` in `src/stiff.blood` and `rodas4_segments` in `src/segments.blood` emit
  `(t, h, Ros23Dense<S>)` per accepted step (forward/backward, contiguous signed segments ending
  at `t1`, no callbacks on rejection or zero span, early stop ends at `report.t`). The cubic
  Hermite interpolant reuses the step's endpoint states and derivatives, so `nfev`, `steps`,
  `rejected`, `state` and `stop` match the plain drivers with no extra field calls.
- 4 new tests in `src/tests/stiff_segments_tests.blood` (211 total) covering forward/backward
  contiguity, closed-form dense accuracy, exact driver parity for all four paths, zero span,
  exhaustion, vector states and zero allocation; docs updated; SIM-029 opened for stiff hybrid
  callbacks.

## 0.30.0 - 2027-01-01

### Added

- Fourth-order L-stable Rodas4 Rosenbrock method: `RODAS4_GAMMA`, `rodas4_step` and `rodas4` in
  `src/stiff.blood`. Six stages share one `Implicit<M>` factor of `W = I - dt/4 * J` per attempt
  with stage increments solving `(I - a J) k_i = a * rhs_i`; the embedded `k6` error estimate
  uses a `-1/4` step exponent, `Ros23Dense` gives cubic Hermite dense output, and `f_end` is
  FSAL-reused by `rodas4`. Coefficients match OrdinaryDiffEq.jl's `Rodas4Tableau` (Hairer &
  Wanner, *Solving ODEs II*, IV.7). Verified fourth-order convergence, L-stability, severe
  stiffness efficiency (11 steps vs 541 for ROS23 on Prothero-Robinson `lambda = -1e5`), exact
  `nfev`, backward, zero span, exhaustion and zero-allocation.
- 4 new tests in `src/tests/stiff_tests.blood` (207 total); docs updated.

## 0.29.1 - 2027-01-01

### Changed

- Updated `package.lock` to `math` at `refs/tags/v0.0.30` via `blood pkg update` for Blood
  `0.0.30` (CI installs the latest toolchain and refused the `v0.0.28` pin); README build tag
  refreshed. No code or API changes; full gate verified on Blood `0.0.30`.

## 0.29.0 - 2027-01-01

### Added

- Adaptive-preconditioned ROS23 observability and events: `ros23_ap_each`,
  `ros23_ap_times` in `src/stiff.blood` and `ros23_ap_event` in `src/events.blood` mirror the
  `ros23_jf_*` contracts on `ros23_ap_core`, with accepted-step callbacks, requested-time
  sampling from `Ros23Dense` (`std.Malformed { at }` validation, duplicates, forward/backward),
  and terminal roots using the shared `Direction`/`EventOptions`/`EventReport` contract with no
  extra field calls.
- 4 new tests in `src/tests/stiff_tests.blood` (203 total) covering step trajectory and driver
  parity, requested-time accuracy/validation/zero span, dense event direction/t0 suppression/
  backward crossing and zero allocation; docs updated; SIM-027 opened for higher-order stiff
  methods.

## 0.28.0 - 2027-01-01

### Added

- Step-adaptive matrix-free preconditioning for larger/custom stiff states:
  `AdaptivePreconditioner<M>` (`prepare(f, t, y, f0, a) -> (Option<M>, calls)` and `apply(m, r)`)
  plus `ros23_ap_step` and `ros23_ap` in `src/stiff.blood`. `prepare` factors a right
  preconditioner once per attempted step at `(t, y, a)` with `a = dt * ROS23_D` and the factor is
  reused by all three BiCGSTAB stage solves instead of being rebuilt on every Krylov
  half-iteration. Built-in scalar and vector states delegate to `Implicit<M>` (one FD shifted
  inverse per attempt); custom states choose their own factor type and report exact `f` call
  counts; a `.None` factor falls back to identity. Same tableau, dense output, controllers and
  `nfev` accounting as `ros23_jf`.
- 4 new tests in `src/tests/stiff_tests.blood` (199 total) covering factor/apply exactness,
  per-attempt FD-call savings over `ros23_jf`, custom diagonal approximate preconditioner on a
  stiff 3D coupled system with closed-form solution, forward/backward/zero-span/exhaustion and
  zero allocation; docs updated; SIM-026 opened for remaining stiff follow-ups.

## 0.27.1 - 2027-01-01

### Changed

- Refreshed `docs/LOOP.md` to remove stale automation and goal wording: the hourly
  `sim continuous goal loop` automation status is checked in OpenCode's controls (pause while
  working directly in the checkout), and the current goal reflects the 0.27.x release line.

## 0.27.0 - 2026-12-31

### Added

- ROS23 terminal events: `locate_event_ros23`, `ros23_event` (direct factor path) and
  `ros23_jf_event` (matrix-free BiCGSTAB path) in `src/events.blood`. Both drivers use the
  shared `Direction`/`EventOptions`/`EventReport` contract of `rk45_event`/`rk853_event`:
  `g(t0, y0) == 0` is suppressed, rejected attempts and failed factors do not test `event`,
  endpoint roots use the accepted state, interior crossings are bisected on the cubic Hermite
  `Ros23Dense` interpolant with no extra field calls (`O(dt^4)` event-time accuracy), backward
  runs use time-based directions, and no-crossing runs match `ros23`/`ros23_jf` in `steps`,
  `rejected`, `nfev`, `stop` and `state`.
- 4 new tests in `src/tests/stiff_tests.blood` (195 total) covering forward/backward linear
  roots, direction selection, endpoint and `t0` suppression, zero spans, no-crossing parity for
  both drivers, a matrix-free particle crossing, a matrix-free scalar root and zero allocation.

## 0.26.0 - 2026-12-31

### Added

- ROS23 accepted-step observers: `ros23_each` (direct factor path) and `ros23_jf_each`
  (matrix-free BiCGSTAB path) in `src/stiff.blood` integrate like `ros23`/`ros23_jf` and call
  `on_step(t, y)` at `t0` and after every accepted step. Rejected attempts and failed factors
  are not reported, early stops report only accepted steps before the stop, a zero-length
  interval calls `on_step(t0, y0)` once with `nfev = 0`, and a no-op observer matches the plain
  driver in `steps`, `rejected`, `nfev`, `stop` and `state`.
- 4 new tests in `src/tests/stiff_tests.blood` (191 total) covering forward/backward trajectory
  recording and parity, matrix-free scalar and particle observers, zero-span/rejected-attempt/
  exhaustion behavior, and zero allocation.

## 0.25.0 - 2026-12-31

### Added

- ROS23 requested-time sampling: `ros23_times` (direct factor path) and `ros23_jf_times`
  (matrix-free BiCGSTAB path) in `src/stiff.blood` integrate like `ros23`/`ros23_jf` and call
  `on_sample(t, y)` at each requested time from the accepted step's cubic Hermite `Ros23Dense`
  interpolant. Times must be sorted in the integration direction and inside `[t0, t1]` (else
  `std.Malformed { at }`); duplicates are allowed, endpoints use the exact states, interior
  samples cost no extra field evaluations, and exhausted runs leave later times unsampled.
  `steps`, `rejected`, `nfev`, `stop` and `state` match the plain drivers.
- 6 new tests in `src/tests/stiff_tests.blood` (187 total) covering direct and matrix-free
  requested-time accuracy and driver parity, forward/backward runs with several times per step,
  duplicates/empty times/zero span/validation, particle sampling, exhaustion and zero
  allocation.

## 0.24.0 - 2026-12-31

### Added

- ROS23 dense output: `Ros23Dense<S>` and `Ros23Step.dense` provide a cubic Hermite interpolant
  over every attempted step with a valid factor, built from endpoint states and derivatives
  (`O(dt^4)` state interpolation error, exact endpoint interpolation by construction, backward
  steps supported). `ros23_step` and `ros23_jf_step` populate it without extra field calls; failed
  factors carry a zero-state placeholder.
- 2 new tests in `src/tests/stiff_tests.blood` (181 total) covering exact linear-ramp dense
  interpolation forward/backward, nonlinear midpoint accuracy on direct and matrix-free steps,
  endpoints, and zero-allocation dense evaluation.

## 0.23.0 - 2026-12-31

### Added

- Built-in vector preconditioner (`InnerProduct.apply_preconditioner` for `DVec2`, `DVec3`,
  `Vec2`, `Vec3`) upgraded from diagonal scaling to the full shifted-system inverse via
  `Implicit.factor`/`solve`; extra finite-difference column evaluations remain counted in
  `report.nfev`, and singular factors fall back to identity. Expanded stiff test coverage (179
  total) with coupled non-diagonal `DVec2` factors and singular fallback.

## 0.22.0 - 2026-12-31

### Added

- Automatic diagonal matrix-free preconditioner for built-in vector states (`DVec2`, `DVec3`,
  `Vec2`, `Vec3`) via `InnerProduct.apply_preconditioner(f, t, y, f0, dt, a, r)`: it estimates
  diagonal Jacobian entries with `InnerProduct.jvp` on basis vectors and includes those extra
  `f` calls in `report.nfev`. The default method delegates to `precondition(r)` with zero extra
  calls; scalar built-ins use identity and `Particle<S>` delegates componentwise.
- 1 new test in `src/tests/stiff_tests.blood` (179 total) covering the default identity path,
  exact extra-call counts, and diagonal factors for `DVec2`, `DVec3` and `Vec2`.

## 0.21.0 - 2026-12-31

### Added

- Right-preconditioned matrix-free ROS23: `InnerProduct.precondition(r)` hook applied to
  BiCGSTAB search vectors. Built-in states use identity preconditioning, `Particle<S>` delegates
  componentwise to `S`, and custom states can return an approximate inverse without changing
  the ODE solution; `jvp`-based call accounting remains exact.
- 1 new test in `src/tests/stiff_tests.blood` (178 total) covering a scaled custom
  preconditioner on a successful `ros23_jf` run and a zero-preconditioner state that proves the
  hook is applied through bounded rejection behavior.

## 0.20.0 - 2026-12-31

### Added

- `InnerProduct.jvp` hook for matrix-free ROS23 Jacobian-vector products. Built-in states use
  the public `finite_difference_jvp` helper; custom `InnerProduct` implementations can override
  `jvp` with an analytic product and return the field-call count so `report.nfev` stays exact.
- 1 new test in `src/tests/stiff_tests.blood` (177 total) covering the default finite-difference
  JVP helper, zero-vector short circuit, and a custom state with analytic JVP showing reduced
  exact `nfev` and correct ODE result.

## 0.19.0 - 2026-12-31

### Added

- `rk853_hybrid2` and `rk853_hybrid3`: DOP853 counterparts of the bounded multi-event DOPRI5
  hybrid drivers, with two or three named event functions, independent per-event `Direction` and
  root-at-start probe state, callback `(index, EventHit<S>)`, earliest-hit selection with
  lower-index ties, `HybridReport.last_event`, forward/backward/reset dispatch and `g` semantics
  matching the DOPRI5 drivers. Lazy `dop853_dense` builds are shared across events on an accepted
  step (+3 in `nfev` once when any event needs a crossing or probe); rejected attempts never build
  the interpolant and `Reset` adds one derivative evaluation.
- 5 new tests in `src/tests/dop853_hybrid_tests.blood` (176 total) covering independent
  directions/indices, independent probes and shared dense builds, three-event Reset/Continue/Stop
  dispatch, single-event parity with `rk853_hybrid`, exact shared dense-stage `nfev` accounting
  and zero-allocation multi-event runs.

## 0.18.0 - 2026-12-31

### Added

- Precision-aware matrix-free ROS23: `InnerProduct` gains default method `krylov_tolerance()`
  (`1e-10`) and `fd_relative()` (`sqrt(f64 eps)`), overridden for `f32`, `math.Vec2` and
  `math.Vec3` (`1e-5` and `sqrt(f32 eps)`) and delegated by `Particle<S>`. BiCGSTAB and the
  matrix-free FD Jacobian-vector products use these hints, improving single-precision accuracy.
- 2 new tests in `src/tests/stiff_tests.blood` (171 total) covering trait defaults/overrides and
  single-precision `ros23_jf` accuracy on scalar and vector states.

## 0.17.1 - 2026-12-31

### Docs and benchmarks

- Audited `docs/STIFF.md`: replaced the two publisher DOI links that return HTTP 403 with
  accessible sources, updated the Boost.Odeint link from 1.85.0 to current docs, and rechecked
  the measured step-count table on shipped v0.17.0 ROS23 code. Synced the measured note in
  `docs/COMPARISON.md`.

## 0.17.0 - 2026-12-31

### Added

- `rk45_hybrid2` and `rk45_hybrid3`: bounded first-class multi-event DOPRI5 hybrid drivers with
  two or three named event functions. Each event keeps its own `Direction` and root-at-start
  probe state; `on_event` receives `(index, EventHit<S>)` and at most one crossing fires per
  accepted step, earliest in integration order with lower index winning ties.
- `HybridReport.last_event: Option<u64>` records the zero-based index of the most recent fired
  event (`None` before any event, `Some(0)` for single-event drivers). On `Stop`, `g` is the
  fired hit's value; on a full multi-event run it is event A's value at the final state.
- 5 new tests in `src/tests/hybrid_robustness_tests.blood` (169 total) covering independent
  directions/indices, independent root-at-start probes, three-event Reset/Continue/Stop dispatch,
  single-event parity with `rk45_hybrid`, and zero-allocation multi-event runs.

## 0.16.0 - 2026-12-30

### Added

- `rk853_segments(f, t0, y0, t1, options, on_segment)` in `src/segments.blood`: DOP853
  counterpart of `rk45_segments` that calls `on_segment(t, h, Dense853<S>)` for every accepted
  step, forward or backward. Segments are contiguous, signed (`h < 0` backward) and end at `t1`,
  or at `report.t` when the run exhausts early; rejected attempts and zero-span runs emit no
  segments. `steps`, `rejected`, `state` and `stop` match `rk853_each`, while every accepted
  segment builds its degree-7 interpolant with `dop853_dense` for the callback. That adds three
  evaluations of `f` per accepted segment to `nfev` (`1 + 12 * (steps + rejected) + 3 * steps`
  with explicit `dt0`, or `2 + ...` with the automatic first-step probe); rejected attempts
  never build dense output and a no-op callback allocates nothing.
- 6 new tests in `src/tests/dop853_segments_tests.blood` (164 total) covering forward/backward
  contiguity, signed widths and dense-output accuracy, exact dense-stage `nfev` accounting from
  a counter closure, zero span, early exhaustion, vector-state segments and zero allocation.

## 0.15.0 - 2026-12-30

### Added

- Backward `rk853_event` runs (`t1 < t0`) with the same time-based `Direction`, root-start
  suppression, endpoint-zero and interior-crossing accounting as forward runs and `rk45_event`;
  no crossing matches `rk853` in reverse, and non-finite fields/events stop like `rk853`.
- 5 new tests in `src/tests/backward_events_tests.blood` (158 total) covering backward
  orientation selection, forward/backward root parity, interior (+3) and endpoint (no dense
  calls) `nfev` accounting, `t0` suppression, and `rk853`/non-finite parity; the backward
  zero-allocation budget now includes `rk853_event`.

## 0.14.0 - 2026-12-30

### Added

- Direct `Implicit<M>` implementations for `f32` (`M = f32`), `math.Vec2`
  (`M = (Vec2, Vec2)`) and `math.Vec3` (`M = (Vec3, Vec3, Vec3)`), so `ros23` and `ros23_step`
  now integrate all six built-in scalar and vector state types without falling back to the
  matrix-free BiCGSTAB path.
- Single-precision finite-difference columns use `sqrt(f32 eps) * max(|y|, |a| * |f0|)` so the
  perturbation is representable in `f32`; factor inversions are computed in `f64` and stored in
  the state precision, with the same singular/non-finite rejection and exact `nfev` accounting
  as the double-precision impls.
- 3 new tests in `src/tests/stiff_tests.blood` (153 total) covering `Implicit` factor/solve and
  singular counts for `f32`/`Vec2`/`Vec3`, single-precision direct `ros23` drivers with exact
  call counts, and a zero-allocation budget for the new direct paths.

## 0.13.2 - 2026-12-30

### Docs and benchmarks

- Audited `docs/COMPARISON.md` against current library versions: SciPy 1.18.1, Rust
  `ode_solvers` 0.6.3, Boost 1.93.0 / Odeint, DifferentialEquations.jl 8.1.2 and SUNDIALS 7.9.0.
- Updated the feature matrix heading to `sim` v0.13.1, refreshed solver/controller/callback
  claims (including `ContinuousOutputModel`, PI defaults, SUNDIALS controllers and static-state
  allocation caveats), aligned measured notes with `docs/STIFF.md` and `docs/BENCHMARKS.md`, and
  replaced the blocked publisher DOI link with the accessible HAL copy while confirming every
  source link returns HTTP 200.

## 0.13.1 - 2026-12-30

### Docs and benchmarks

- Recorded the `sim.bench_*` reference baseline in
  `docs/benchmarks/baseline-windows-x86_64-2026-12-30.json` (Windows 11, Intel Core Ultra 7 165H,
  Blood 0.0.28, `--samples 5 --warmup-ms 100 --min-ms 100`).
- Added `docs/BENCHMARKS.md` with the measured medians/p95/peak RSS, environment, save command and
  an optional `--compare` workflow (copy the baseline to a temp path outside the checkout first);
  documented in CONTRIBUTING, README and ARCHITECTURE that timing comparison is not a required CI
  gate.

## 0.13.0 - 2026-12-30

### Added

- `rk853_hybrid` in `src/dop853_hybrid.blood`: DOP853 counterpart of `rk45_hybrid` with
  `Continue`/`Stop`/`Reset` callbacks on `Dense853`, reusing `EventAction`/`HybridReport`,
  `Direction`, `EventOptions` (including `probe`) and `StopReason`. Supports forward and backward
  runs, multi-event product dispatch, root-at-start probing and signed `Reset` step caps.
- Exact `nfev`: 12 calls per attempt like `rk853`, +3 only on accepted steps that build the
  degree-7 interpolant (candidate crossing or root-at-start probe), +1 on `Reset` derivative
  re-evaluation; rejected attempts never build the interpolant. Without crossings the report
  matches `rk853`.
- 8 new tests in `src/tests/dop853_hybrid_tests.blood` (150 total) covering terminal parity and
  dense-stage accounting, repeated bounces, Continue/Stop, short-root probe configurability,
  backward Stop/Reset, no-crossing parity with `rk853`, Reset call accounting and zero-allocation.

## 0.12.0 - 2026-12-30

### Added

- `EventOptions.probe` (default `1e-4`, validated in `(0, 1)` by `rk45_hybrid`): configurable
  root-at-start probe fraction so arcs shorter than the default probe can still fire; terminal
  event drivers ignore the field.
- Documented multi-event callback shape: combine event functions as
  `event(t, y) = g_a(t, y) * g_b(t, y)` with `Direction.Any` and dispatch inside `on_event` from
  the hit state.
- 4 new tests in `src/tests/hybrid_robustness_tests.blood` (142 total) covering configured
  small-probe detection of a root shorter than the default probe, Reset/Stop and Continue/Stop
  two-event dispatch, and zero-allocation for the probe path.

## 0.11.0 - 2026-12-30

### Added

- `rk45_segments(f, t0, y0, t1, options, on_segment)`: emits `(t, dt, Dense<S>)` for every
  accepted DOPRI5 step, forward or backward. Consecutive segments are contiguous, the last ends
  at `t1`, rejected attempts and zero-span runs emit nothing, exhaustion leaves the last segment
  ending at `report.t`, the integration matches `rk45_each` (`steps`, `rejected`, `nfev`, `stop`,
  `state`), and a no-op callback allocates nothing.
- 5 new tests in `src/tests/segments_tests.blood` (138 total) covering forward/backward
  contiguity, dense accuracy inside each segment, zero span, early exhaustion, vector states
  and zero-allocation budgets.

## 0.10.0 - 2026-12-30

### Added

- Backward event and hybrid runs: `rk45_event` and `rk45_hybrid` accept `t1 < t0`. `Direction`
  is now defined with respect to increasing time for every run (`Rising` = negative to positive
  as time increases, `Falling` = positive to negative); roots are encountered in integration
  order (decreasing time for backward runs). A zero at the start of a step (including `t0`) is
  excluded and a zero at the step end is included for both directions.
- `locate_event` and `locate_event853` accept forward and backward dense steps with time-based
  direction; `rk45_hybrid` backward `Continue`/`Stop`/`Reset` handle signed remaining time and
  root-at-start probing.
- 6 new tests in `src/tests/backward_events_tests.blood` (133 total) for backward dense-step
  location on DOPRI5/DOP853, backward direction filtering, forward/backward root parity, `t0`
  suppression, backward hybrid Stop/Continue/Reset and zero-allocation budgets.

## 0.9.0 - 2026-12-30

### Added

- Terminal events on DOP853 dense output: `locate_event853(dense, event, t, dt, event_options)`
  and `rk853_event(f, event, t0, y0, t1, options, event_options)` in `src/events.blood`, sharing
  `Direction`, `EventOptions`, `EventHit<S>` and `EventReport<S>` with the DOPRI5 helpers.
- `rk853_event` mirrors `rk853` without crossings (same PI/I, Hairer first step, `StopReason`,
  `nfev`); endpoint zeros use the accepted state with no extra calls, interior crossings build
  the degree-7 interpolant (three extra evaluations) and include them in `nfev`.
- 8 new tests in `src/tests/dop853_events_tests.blood` (127 total) for dense-step roots, terminal
  projectile event, direction filtering, no-crossing parity, t0-zero suppression, zero span,
  non-finite event/derivative, dense-stage `nfev` accounting and zero-allocation budgets.

## 0.8.0 - 2026-12-30

### Added

- `rk853_each`: DOP853 accepted-step observer with the same PI/I controller, automatic first
  step, `StopReason` and exact `nfev` conventions as `rk853`/`rk45_each`; forward and backward
  runs, zero span calls the observer once with no `f` calls, no-op callbacks allocate nothing.
- `rk853_times`: requested-time sampling on DOP853 degree-7 dense output, forward and backward;
  builds the interpolant only on accepted steps that cover an interior requested time, adding
  three field evaluations to `nfev` for those steps; validates sorted times and fails with
  `std.Malformed { at }`.
- 8 new tests in `src/tests/dop853_drivers_tests.blood` (119 total) covering observer parity,
  exact `nfev`, dense-stage accounting, backward/duplicate/zero-span/empty times, validation,
  exhaustion and zero-allocation budgets.

## 0.7.0 - 2026-12-30

### Added

- Stiff solver promoted from the spike branch: `InnerProduct`, `Implicit<M>` (factor returns
  `(Option<M>, calls)`), `ROS23_D`, `ROS23_E32`, `Ros23Step<S>`, `ros23_step`, `ros23`,
  `ros23_jf_step`, `ros23_jf` in `src/stiff.blood`.
- ROS23 (Shampine-Reichelt modified Rosenbrock triple, order 2, L-stable) shares `Options`,
  `Report`, `StopReason`, exact `nfev`, automatic first step and the PI/I controller with the
  explicit drivers; direct factor path for `f64`/`DVec2`/`DVec3`, matrix-free BiCGSTAB path for
  any `InnerProduct` state (including `Particle<S>` and single-precision vectors).
- `docs/STIFF.md` (method notes, measured table, limits, references) and `examples/stiff.blood`.
- 16 stiff tests (total 111): direct and matrix-free steps, order, L-stability,
  Prothero-Robinson, 2D/3D linear, nonlinear stiff, particle, backward, limits, non-finite
  handling, allocation budget, single-precision smoke, stop reasons and exact `nfev`.

### Changed

- `InnerProduct`, `Implicit<M>` and the ROS23 drivers use the v0.4+ diagnostics (`stop`, `nfev`),
  PI controller and Hairer-style first step. `Implicit.factor` now returns `(Option<M>, u64)`.

## 0.6.1 - 2026-12-30

### Added

- `docs/LOOP.md` (continuous improvement loop protocol) and `docs/ISSUES.md` (seeded issue
  ledger with SIM-001 through SIM-008 and run log).

## 0.6.0 - 2026-12-30

### Added

- `rk45_times`: sample `Dense` output at a sorted slice of requested times (forward and
  backward), without shrinking steps; invalid or misordered times fail with `std.Malformed`.
- N-body helpers in `src/nbody.blood`: `Body<S>`, `Body.at`, `Body.new`, `nbody_accel`,
  `nbody_step` (symplectic kick-drift-kick, pairwise momentum-conserving impulses) and
  `nbody_energy`, all allocation-free with softening and zero-separation guards.
- `src/bench.blood`: `blood bench` entry points for RK4, DOPRI5, DOP853, Verlet, Yoshida-4 and
  three-body N-body.
- `examples.nbody` workspace example.
- Tests for requested-time sampling and N-body helpers; total 95 tests.

### Changed

- README, ARCHITECTURE, COMPARISON, ROADMAP, CONTRIBUTING and AGENTS document the new modules,
  contracts and benchmark commands.

## 0.5.0 - 2026-12-30

### Changed

- Repository layout: library modules moved to `src/` and tests to `src/tests/`; `package.blood`
  now sets `src: "src"`. Public API and symbol paths are unchanged.
- Added root `workspace.blood` with the root `sim` package and a new `examples/` member.
- `README.md` reorganized around quickstart, API sections, examples, repository layout and links
  to `docs/ARCHITECTURE.md`, `docs/COMPARISON.md`, `docs/ROADMAP.md`.
- `AGENTS.md` updated for the new layout and shared helper contracts.

### Added

- `examples/orbit.blood`, `examples/bounce.blood`, `examples/lorenz.blood` and
  `examples/README.md`.
- `CONTRIBUTING.md`, `CHANGELOG.md`, `docs/ARCHITECTURE.md`, `docs/COMPARISON.md`,
  `docs/ROADMAP.md`.
- GitHub Actions workflow `.github/workflows/ci.yml` running check, lint, tests (debug and
  release) and the examples on Ubuntu 24.04.

## 0.4.0 - 2026-12-30

### Added

- Dormand-Prince 8(5,3) (`rk853`, `rk853_step`, `Step853`, `Dense853`) with degree-7 dense
  output; coefficients bit-verified against SciPy `dop853_coefficients.py`.
- Hybrid event callbacks (`rk45_hybrid`, `EventAction { Continue, Stop, Reset }`,
  `HybridReport`) with root-at-start probe.
- `Options.pi` PI step-size controller (default) with I-only fallback; Hairer-style automatic
  first step with fallback; `StopReason` and exact `nfev` on `Report`, `EventReport` and
  `HybridReport`.

### Changed

- Non-finite derivatives now stop immediately with `stop = NonFinite` instead of shrinking to a
  stall.
- `rk45`, `rk45_each`, `rk45_event`, `rk45_hybrid` and `rk853` share the PI controller, first-step
  heuristic and diagnostics conventions.
- 83 tests (debug and release), zero-allocation budgets extended to DOP853, hybrid and event
  paths.

### Branches

- `feat/stiff-spike`: ROS23 prototype with `InnerProduct`/`Implicit<M>` traits and matrix-free
  BiCGSTAB, not part of the package surface.

## 0.3.0 - 2026-12-30

### Added

- Terminal event location on dense output: `Direction`, `EventOptions`, `EventHit`,
  `EventReport`, `locate_event`, `rk45_event`.
- Accepted-step observer `rk45_each`.
- Backward time integration in `rk45_step`, `rk45` and `rk45_each`.

### Fixed

- Finite `t0`/`t1` with overflowing span no longer burns `max_steps`; `finite(t1 - t0)` is
  required and `dt_next` is capped at `±std.f64.MAX`.
- Subnormal/narrow spans fall back to a whole-interval first step instead of exhausting with zero
  attempts.
- Documentation corrections for dense endpoints, Hermite velocity order, non-finite derivatives,
  install requirements and coverage claims.

## 0.2.0 - 2026-12-30

### Added

- Per-component error scaling via `Space.scaled_error`; multi-scale tolerance test.
- FSAL reuse in the DOPRI5 driver.
- Quartic dense output on `Step.dense` (`Dense.eval`).
- `Options.dt0` for an explicit first step.
- Fourth-order Yoshida symplectic stepper (`yoshida4_step`).
- Cubic Hermite particle interpolation (`Particle.hermite`).
- Zero-allocation budget test.

## 0.1.0 - 2026-12-30

### Added

- Initial version: `Space` trait and vector-space impls, fixed-step `euler_step`,
  `midpoint_step`, `rk4_step`, adaptive DOPRI5 (`rk45_step`, `rk45`), `Particle` mechanics
  (`symplectic_euler_step`, `velocity_verlet_step`, `kinetic_energy`), 16 tests.
