# Roadmap

## Shipped

| Version | Highlights |
| --- | --- |
| 0.1.0 | `Space` trait, fixed-step Euler/midpoint/RK4, DOPRI5 step/driver, `Particle`, symplectic Euler, velocity Verlet |
| 0.2.0 | Per-component `scaled_error`, FSAL, quartic dense output, `Options.dt0`, Yoshida-4, Hermite interpolation, zero-allocation budget |
| 0.3.0 | Terminal event location (`locate_event`, `rk45_event`), observer `rk45_each`, backward time, span overflow/underflow fixes, behavior-based tests |
| 0.4.0 | PI controller (`Options.pi`), Hairer-style automatic first step, `StopReason` and exact `nfev`, DOP853 with degree-7 dense output, hybrid `EventAction` callbacks (`rk45_hybrid`) |
| 0.5.0 | Organized repository: `src/` and `src/tests/`, `examples/` workspace member, `docs/`, CI workflow, contributor guides; no public API change |
| 0.6.0 | `rk45_times` requested-time dense sampling, N-body gravity helpers (`Body`, `nbody_accel`, `nbody_step`, `nbody_energy`), `blood bench` suites, `examples.nbody` |
| 0.6.1 | Continuous goal loop protocol (`docs/LOOP.md`) and issue ledger (`docs/ISSUES.md`) |
| 0.7.0 | Stiff solver promoted: `InnerProduct`, `Implicit<M>`, ROS23 direct and matrix-free drivers with shared `Options`/`Report`/`StopReason`/exact `nfev`, `examples.stiff`, `docs/STIFF.md` |
| 0.8.0 | DOP853 driver observability: `rk853_each` accepted-step observer and `rk853_times` requested-time sampler (degree-7 dense output, dense-stage `nfev` accounting) |
| 0.9.0 | Terminal events on DOP853 dense output: `locate_event853`, `rk853_event` with shared direction/options/report and dense-stage `nfev` accounting |
| 0.10.0 | Backward event and hybrid runs (`rk45_event`, `rk45_hybrid`, backward `locate_event`/`locate_event853`) with time-based `Direction` and signed reset steps |
| 0.11.0 | `rk45_segments`: per-step quartic `Dense<S>` callbacks for buffering/plotting, contiguous forward/backward segments, zero-allocation |
| 0.12.0 | Hybrid robustness: configurable `EventOptions.probe` for root-at-start arcs and documented two-event product callback shape |
| 0.13.0 | DOP853 hybrid callbacks: `rk853_hybrid` Continue/Stop/Reset on `Dense853` with lazy dense-stage accounting, backward runs and configurable probe |
| 0.13.1 | Benchmark baseline recorded in `docs/benchmarks/` with environment details and optional compare workflow in `docs/BENCHMARKS.md` (not a CI gate) |
| 0.13.2 | `docs/COMPARISON.md` audited against SciPy 1.18.1, `ode_solvers` 0.6.3, Boost 1.93.0 / Odeint, DifferentialEquations.jl 8.1.2 and SUNDIALS 7.9.0; feature matrix updated to `sim` v0.13.1 and all source links checked |
| 0.14.0 | Direct ROS23 `Implicit<M>` impls for `f32`, `math.Vec2` and `math.Vec3` with f32-scaled finite differences, exact `nfev`, singular-factor handling and zero-allocation tests |
| 0.15.0 | Backward `rk853_event` runs with time-based `Direction`, `t0` suppression, endpoint/interior dense-stage accounting and `rk853`/non-finite parity |
| 0.16.0 | `rk853_segments`: per-step degree-7 `Dense853<S>` callbacks for buffering/plotting, contiguous forward/backward segments, +3 dense-stage `nfev` per accepted segment, zero-allocation |
| 0.17.0 | First-class multi-event hybrid drivers `rk45_hybrid2`/`rk45_hybrid3` with independent per-event directions and root-at-start probes, callback/report event indices, reset/continue/stop dispatch and zero-allocation tests |
| 0.17.1 | `docs/STIFF.md` references audited: stale links replaced, Boost link updated, measured step-count table rechecked on v0.17.0 code and synced with COMPARISON.md |
| 0.18.0 | Precision-aware matrix-free ROS23: `InnerProduct.krylov_tolerance()`/`fd_relative()` defaults with single-precision overrides, improved single-precision `ros23_jf` accuracy and zero-allocation regression tests |
| 0.19.0 | DOP853 multi-event hybrid overloads `rk853_hybrid2`/`rk853_hybrid3` with per-event directions/probes, shared lazy dense-stage accounting, reset/continue/stop dispatch and zero-allocation tests |
| 0.20.0 | User-supplied matrix-free Jacobian-vector hooks via `InnerProduct.jvp` plus public `finite_difference_jvp` helper, with exact call accounting tests |
| 0.21.0 | Right-preconditioner hook `InnerProduct.precondition` wired through BiCGSTAB (identity built-ins, componentwise `Particle<S>` delegation) with custom preconditioner tests |
| 0.22.0 | Automatic diagonal matrix-free preconditioner for built-in vector states via `InnerProduct.apply_preconditioner`, exact extra-`nfev` accounting and preconditioner tests |
| 0.23.0 | Full shifted-system inverse preconditioner for built-in vector states via `Implicit.factor`/`solve`, with coupled-field and singular-fallback tests |
| 0.24.0 | ROS23 cubic Hermite dense output (`Ros23Dense<S>`, `Ros23Step.dense`) for direct and matrix-free steps with forward/backward linear and nonlinear tests |
| 0.25.0 | ROS23 requested-time sampling (`ros23_times`, `ros23_jf_times`) from cubic Hermite dense output with validation, duplicates, backward/exhaustion/particle tests and zero-allocation budgets |
| 0.26.0 | ROS23 accepted-step observers (`ros23_each`, `ros23_jf_each`) for direct and matrix-free drivers with forward/backward trajectory, rejected-attempt, zero-span, exhaustion and zero-allocation tests |
| 0.27.0 | ROS23 terminal events (`ros23_event`, `ros23_jf_event`, `locate_event_ros23`) on cubic Hermite dense output with forward/backward, endpoint/t0 suppression, no-crossing parity, particle and zero-allocation tests |
| 0.27.1 | Refreshed `docs/LOOP.md` automation and goal wording |
| 0.28.0 | Step-adaptive matrix-free preconditioning (`AdaptivePreconditioner<M>`, `ros23_ap_step`, `ros23_ap`) with one factor per attempt for built-in and custom states, exact call counts and zero-allocation tests |
| 0.29.0 | Adaptive-preconditioned ROS23 observer, requested-time sampling and terminal event drivers (`ros23_ap_each`, `ros23_ap_times`, `ros23_ap_event`) with validation, backward runs, parity and zero-allocation tests |
| 0.29.1 | `package.lock` updated to `math` `v0.0.30` for the Blood 0.0.30 CI toolchain |
| 0.30.0 | Fourth-order L-stable Rodas4 stiff method (`RODAS4_GAMMA`, `rodas4_step`, `rodas4`) with one factor per six-stage attempt, `k6` error control, Hermite dense output, convergence/L-stability/stiffness tests |
| 0.31.0 | Dense-output segments for all stiff drivers (`ros23_segments`, `ros23_jf_segments`, `ros23_ap_segments`, `rodas4_segments`) with exact driver parity and zero-allocation tests |
| 0.32.0 | Stiff hybrid Continue/Stop/Reset callbacks (`ros23_hybrid`, `ros23_jf_hybrid`, `ros23_ap_hybrid`, `rodas4_hybrid`) on cubic Hermite dense output with probing, backward runs and exact `nfev` |
| 0.33.0 | Matrix-free fourth-order Rodas4 (`rodas4_jf_step`, `rodas4_jf`, `rodas4_ap_step`, `rodas4_ap`) with BiCGSTAB and step-adaptive preconditioning for custom states |
| 0.34.0 | Fifth-order L-stable Rodas5 (`RODAS5_GAMMA`, `rodas5_step`, `rodas5`) with eight-stage shared factor, `k8` error control, Hermite dense output and fifth-order/L-stability tests |
| 0.35.0 | Rodas5 observability and events (`rodas5_each`, `rodas5_times`, `rodas5_segments`, `rodas5_event`, `rodas5_hybrid`) with exact driver parity and zero-allocation tests |
| 0.36.0 | Matrix-free fifth-order Rodas5 (`rodas5_jf_step`, `rodas5_jf`, `rodas5_ap_step`, `rodas5_ap`) for custom `InnerProduct` states |
| 0.37.0 | Stiff benchmark suite (ROS23/Rodas4/Rodas5) and measured baseline in `docs/BENCHMARKS.md` |
| 0.38.0 | Sixth-order symplectic Yoshida composition (`yoshida6_step`) with order/reversibility/energy-drift tests and `bench_yoshida6_orbit` |
| 0.39.0 | Matrix-free Rodas4/Rodas5 observability surface (`_each`, `_times`, `_segments`, `_event`, `_hybrid` on `rodas4_jf`, `rodas4_ap`, `rodas5_jf`, `rodas5_ap`) with exact `nfev`, backward and custom-state tests |
| 0.40.0 | Multi-event hybrid drivers for all three ROS23 paths (`ros23_*_hybrid2`/`3`) with independent directions/probes, earliest-hit and tie selection, backward/Reset parity, exact `nfev` and zero-allocation tests |
| 0.41.0 | Multi-event hybrid drivers for all Rodas4/Rodas5 paths (`rodas4_*_hybrid2`/`3`, `rodas5_*_hybrid2`/`3`) with exact driver/`nfev` parity, Reset/backward/zero-allocation tests and docs updates |
| 0.42.0 | Adaptive variable-step BDF2 (`bdf2`, `bdf2_each`, `bdf2_times`, `bdf2_segments`, `bdf2_event`) with Richardson error control, cubic Hermite dense output, exact `nfev`, backward/zero-allocation tests and docs updates |
| 0.43.0 | Matrix-free and adaptive-preconditioned BDF2 (`bdf2_jf`, `bdf2_ap` and their `_each`/`_times`/`_segments`/`_event` drivers) with exact Krylov/preconditioner `nfev`, custom-state tests and zero allocation |

The live queue for the continuous goal loop is [ISSUES.md](ISSUES.md); its protocol is
[LOOP.md](LOOP.md). The roadmap below is the strategy that seeds it.

## Next priorities

1. **Stiff follow-ups.** Higher-order BDF or Radau IIA methods, driven by the ledger.

## Non-goals for now

- Rigid-body dynamics, collision detection or a full game physics engine. `sim` stays an ODE and
  particle integrator; use a dedicated physics package for constraints and contacts.
- A trait-object solver abstraction (`dyn` is not available in Blood) or pluggable external linear
  solvers.
- Units or dimensional analysis.

## Reproducing the audits

The pre-0.4.0 audits and prototypes are recorded in the conversation history; the release tags
`v0.2.0`, `v0.3.0` and `v0.4.0` pin the audited states. The stiff spike (`feat/stiff-spike`,
pushed to origin) was reviewed and promoted in 0.7.0; see [STIFF.md](STIFF.md).
