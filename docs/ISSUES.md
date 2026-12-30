# Issue ledger

Worked by the continuous goal loop described in [LOOP.md](LOOP.md). One issue per run. Update the
Status and Evidence columns, then append a Run log row.

Status values: `open`, `in-progress`, `resolved`, `blocked`, `wontfix`.

## Open issues

| ID | Priority | Status | Scope and acceptance | Evidence |
| --- | --- | --- | --- | --- |
| SIM-001 | P1 | open | **Promote or retire the ROS23 stiff solver.** Review `feat/stiff-spike` (`InnerProduct`, `Implicit<M>`, `ros23_step`, `ros23`, matrix-free `ros23_jf_step`, `ros23_jf`). Either merge a reviewed API into `src/` with `Options`/`Report`/`StopReason`/`nfev` consistency, docs, tests (stiff decay, Prothero-Robinson, stability where DOPRI5 struggles, zero-allocation) or record a decision not to ship and archive the design note in `docs/`. | branch `feat/stiff-spike` at `9c55131`, `STIFF_DESIGN.md` |
| SIM-002 | P1 | open | **DOP853 driver observability.** Add `rk853_each` (accepted-step observer) and `rk853_times` (requested-time dense sampling) with the same PI/Hairer/`StopReason`/`nfev` semantics as `rk45_each`/`rk45_times`; tests for forward, backward, zero span, exhaustion, validation and zero-allocation; README/ARCHITECTURE updates. | `src/dop853.blood`, `src/observe.blood`, `src/times.blood` |
| SIM-003 | P1 | open | **Event location on DOP853.** Provide terminal event location on `Dense853` (for example `locate_event853`/`rk853_event` or a shared dense-evaluator abstraction) with `Direction`, `EventOptions`, `EventReport`, dense-output root accuracy, no-finite-event safety and tests; keep `locate_event` for DOPRI5 source-compatible. | `src/events.blood`, `src/dop853.blood` |
| SIM-004 | P2 | open | **Backward event and hybrid runs.** Allow `rk45_event` and `rk45_hybrid` when `t1 < t0`; define and document `Direction` with respect to increasing time; handle the root at `t0` consistently and test forward/backward parity, resets and exhaustion. | `src/events.blood`, `src/hybrid.blood` |
| SIM-005 | P2 | open | **Dense segments for callers.** Add a segment/step callback API (for example `rk45_segments`) that hands out `(t, dt, Dense<S>)` for accepted steps so callers can build a reusable interpolant or plot buffer; tests for forward/backward, dense eval inside each segment, zero span and zero-allocation. | `src/adaptive.blood`, `src/times.blood` |
| SIM-006 | P2 | open | **Hybrid robustness.** Support more than one event function (or a documented multi-event callback shape) and replace the fixed `HYBRID_PROBE` fraction with an adaptive or configurable probe so short bouncing arcs keep firing; test repeated impacts, Continue/Reset/Stop mixes, and zero-allocation. | `src/hybrid.blood` |
| SIM-007 | P3 | open | **Record benchmark baselines.** Run `blood bench -k bench_ --save <name>` on the current machine, record the results in `docs/` (or a CI artifact) and add a repeatable compare step to the contributor docs without making noisy timing a required CI gate. | `src/bench.blood`, `docs/` |
| SIM-008 | P3 | open | **Audit `docs/COMPARISON.md` against current versions.** Refresh solver lists for SciPy, Rust `ode_solvers`, Boost.Odeint, DifferentialEquations.jl and SUNDIALS, confirm every link opens and every claim matches `sim` v0.6.x, and update the comparison table. | `docs/COMPARISON.md` |

## Resolved / archived

| ID | Status | Resolution | Evidence |
| --- | --- | --- | --- |
| SIM-000 | resolved | Initial release series 0.1.0-0.6.0: fixed/adaptive solvers, dense output, events, hybrid callbacks, N-body, requested-time sampling, repository organization, CI, docs and benchmarks. | tags `v0.1.0`-`v0.6.0`, `e8409b5` |

## Run log

| Date (UTC) | Issue | Result | Commit / tag | Verification |
| --- | --- | --- | --- | --- |
| 2026-12-30 | loop setup | created loop protocol and ledger; baseline 0.6.1 docs-only release | `v0.6.1` | `blood check`, `blood lint`, 95/95 tests debug+release, 4 examples, benchmarks smoke, CI green |
