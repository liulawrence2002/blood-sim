# Issue ledger

Worked by the continuous goal loop described in [LOOP.md](LOOP.md). One issue per run. Update the
Status and Evidence columns, then append a Run log row.

Status values: `open`, `in-progress`, `resolved`, `blocked`, `wontfix`.

## Open issues

| ID | Priority | Status | Scope and acceptance | Evidence |
| --- | --- | --- | --- | --- |
| SIM-005 | P2 | open | **Dense segments for callers.** Add a segment/step callback API (for example `rk45_segments`) that hands out `(t, dt, Dense<S>)` for accepted steps so callers can build a reusable interpolant or plot buffer; tests for forward/backward, dense eval inside each segment, zero span and zero-allocation. | `src/adaptive.blood`, `src/times.blood` |
| SIM-006 | P2 | open | **Hybrid robustness.** Support more than one event function (or a documented multi-event callback shape) and replace the fixed `HYBRID_PROBE` fraction with an adaptive or configurable probe so short bouncing arcs keep firing; test repeated impacts, Continue/Reset/Stop mixes, and zero-allocation. | `src/hybrid.blood` |
| SIM-007 | P3 | open | **Record benchmark baselines.** Run `blood bench -k bench_ --save <name>` on the current machine, record the results in `docs/` (or a CI artifact) and add a repeatable compare step to the contributor docs without making noisy timing a required CI gate. | `src/bench.blood`, `docs/` |
| SIM-008 | P3 | open | **Audit `docs/COMPARISON.md` against current versions.** Refresh solver lists for SciPy, Rust `ode_solvers`, Boost.Odeint, DifferentialEquations.jl and SUNDIALS, confirm every link opens and every claim matches `sim` v0.7.x, and update the comparison table. | `docs/COMPARISON.md` |
| SIM-010 | P2 | open | **Hybrid callbacks for DOP853.** Add `EventAction<S>`/`HybridReport<S>`-style Continue/Stop/Reset callbacks on `Dense853` (`rk853_hybrid` or equivalent) sharing `Options`/`EventOptions`/`StopReason`/exact `nfev` (including dense-stage accounting and reset reinitialisation), with bouncing-ball or oscillator tests, zero-allocation budget, docs and `docs/ARCHITECTURE.md` updates. | `src/events.blood`, `src/hybrid.blood`, `src/dop853.blood` |
| SIM-011 | P3 | open | **Backward event runs for DOP853.** Extend `rk853_event` to `t1 < t0` with the time-based `Direction` contract now used by `rk45_event` and backward `locate_event853`; test forward/backward parity, `t0` suppression, dense-stage `nfev` accounting and non-finite/rk853 parity. | `src/events.blood`, `src/dop853.blood` |
| SIM-009 | P3 | open | **Stiff follow-ups from SIM-001 review.** Add `Implicit<M>` impls for `f32`/`math.Vec2`/`math.Vec3` (or a tuple-free factor), a precision-aware BiCGSTAB tolerance or preconditioning, optional user-supplied Jacobian/JVP hooks, and ROS23 dense output/events. Acceptance: at least one of these lands with behavior tests, docs in `docs/STIFF.md` and no regression in single-precision smoke tests. | `docs/STIFF.md` Limitations; `src/stiff.blood` |

## Resolved / archived

| ID | Status | Resolution | Evidence |
| --- | --- | --- | --- |
| SIM-000 | resolved | Initial release series 0.1.0-0.6.0: fixed/adaptive solvers, dense output, events, hybrid callbacks, N-body, requested-time sampling, repository organization, CI, docs and benchmarks. | tags `v0.1.0`-`v0.6.0`, `e8409b5` |
| SIM-001 | resolved | ROS23 stiff solver promoted from `feat/stiff-spike`: `InnerProduct`, `Implicit<M>` (factor returns `(Option<M>, calls)`), `ROS23_D`, `ROS23_E32`, `Ros23Step`, `ros23_step`, `ros23`, `ros23_jf_step`, `ros23_jf` in `src/stiff.blood`, wired to shared `Options`/`Report`/`StopReason`/exact `nfev`/PI controller/Hairer first step; `docs/STIFF.md`, `examples/stiff.blood`, 16 stiff tests (111 total). | `6aa312c`, tag `v0.7.0`; `docs/STIFF.md`; `blood test` 111/111 debug+release |
| SIM-002 | resolved | DOP853 driver observability: `rk853_each` and `rk853_times` added to `src/dop853.blood` with PI/I, Hairer first step, `StopReason`, exact `nfev` (dense-stage +3 only when an interior requested time is sampled), sorted-time validation, forward/backward, zero span, exhaustion and zero-allocation tests; README/ARCHITECTURE/COMPARISON/ROADMAP/CHANGELOG updated; 8 new tests (119 total). | `8a63c59`, tag `v0.8.0`; `src/tests/dop853_drivers_tests.blood`; `blood test` 119/119 debug+release |
| SIM-003 | resolved | Terminal events on DOP853 dense output: `locate_event853` and `rk853_event` added to `src/events.blood`, sharing `Direction`/`EventOptions`/`EventHit`/`EventReport`; endpoint zeros use the accepted state with no extra calls, interior crossings build the degree-7 interpolant (+3 in `nfev`); tests for dense-step root, projectile terminal event, direction filtering, no-crossing parity, t0 suppression, zero span, non-finite event/field, dense-stage `nfev` accounting and zero-allocation; docs updated; 8 new tests (127 total). | `5c650cf`, tag `v0.9.0`; `src/tests/dop853_events_tests.blood`; `blood test` 127/127 debug+release |
| SIM-004 | resolved | Backward event and hybrid runs: `rk45_event` and `rk45_hybrid` accept `t1 < t0`; `Direction` defined with respect to increasing time for every direction; `crossed_step` encodes step-start excluded/step-end included; `locate_event`/`locate_event853` handle backward dense steps; hybrid backward Continue/Stop/Reset with signed remaining interval and root-at-start probe; 6 new tests (133 total); README/ARCHITECTURE/COMPARISON/ROADMAP/CHANGELOG/AGENTS updated; SIM-011 opened for backward `rk853_event`. | `532811f`, tag `v0.10.0`; `src/tests/backward_events_tests.blood`; `blood test` 133/133 debug+release |

## Run log

| Date (UTC) | Issue | Result | Commit / tag | Verification |
| --- | --- | --- | --- | --- |
| 2026-12-30 | loop setup | created loop protocol and ledger; baseline 0.6.1 docs-only release | `v0.6.1` | `blood check`, `blood lint`, 95/95 tests debug+release, 4 examples, benchmarks smoke, CI green |
| 2026-12-30 | SIM-001 | resolved: ROS23 stiff solver promoted with shared diagnostics/controller; docs/STIFF.md; examples/stiff.blood; SIM-009 opened for follow-ups | `6aa312c`, tag `v0.7.0` | `blood check` ok, `blood lint` 0, 111/111 tests debug + release, 5 examples run, 7 benchmarks smoke, consumer install of `v0.7.0` |
| 2026-12-30 | SIM-002 | resolved: `rk853_each` and `rk853_times` added to DOP853 drivers with exact `nfev` dense-stage accounting, validation, backward/zero-span/exhaustion tests; docs updated | `8a63c59`, tag `v0.8.0` | `blood check` ok, `blood lint` 0, 119/119 tests debug + release, 5 examples run, 7 benchmarks smoke, consumer install of `v0.8.0` |
| 2026-12-30 | SIM-003 | resolved: `locate_event853` and `rk853_event` on DOP853 dense output with direction filtering, endpoint/interior `nfev` accounting, non-finite handling and zero-allocation tests; docs updated; SIM-010 opened for DOP853 hybrid callbacks | `5c650cf`, tag `v0.9.0` | `blood check` ok, `blood lint` 0, 127/127 tests debug + release, 5 examples run, 7 benchmarks smoke, consumer install of `v0.9.0` |
| 2026-12-30 | SIM-004 | resolved: backward `rk45_event`/`rk45_hybrid` with time-based `Direction`, backward `locate_event`/`locate_event853`, `t0` suppression, signed Reset step cap and root-at-start probe; tests and docs updated; SIM-011 opened for backward `rk853_event` | `532811f`, tag `v0.10.0` | `blood check` ok, `blood lint` 0, 133/133 tests debug + release, 5 examples run, 7 benchmarks smoke, consumer install of `v0.10.0` |
