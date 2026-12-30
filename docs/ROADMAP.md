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

The live queue for the continuous goal loop is [ISSUES.md](ISSUES.md); its protocol is
[LOOP.md](LOOP.md). The roadmap below is the strategy that seeds it.

## Next priorities

1. **Promote or retire the stiff prototype.** Branch `feat/stiff-spike` holds `InnerProduct`,
   `Implicit<M>`, `ros23_step`/`ros23` and matrix-free `ros23_jf_step`/`ros23_jf` with a
   design note (`STIFF_DESIGN.md`). Promotion needs: API naming review, `Implicit` impls for
   `f32`/`Vec2`/`Vec3`, precision-aware linear tolerance and preconditioning, optional
   user-supplied Jacobian/JVP, and reconciliation with the v0.4 PI/Hairer/diagnostics contract.
2. **`rk853` driver APIs.** Expose dense output segments, an accepted-step observer and event
   location on `Dense853`, so DOP853 can use callbacks and `rk45_hybrid`-style resets.
3. **Backward event runs.** Events and hybrid callbacks are forward-only; define `Direction`
   semantics for decreasing time and test them.
4. **Dense segments / buffered output.** `rk45_times` samples at requested times through a
   callback; a `rk45_segments`-style API handing out `(t, dt, Dense<S>)` would let callers build
   a reusable interpolant or plot buffer.
5. **Hybrid robustness.** Multiple event functions, a configurable root-at-start probe or
   adaptive probe for short arcs (Zeno guard), and documented state-reset accuracy limits.
6. **Benchmark baselines.** Record `blood bench --save` baselines for the `sim.bench_*` suite in
   CI or release notes so regressions are visible.

## Non-goals for now

- Rigid-body dynamics, collision detection or a full game physics engine. `sim` stays an ODE and
  particle integrator; use a dedicated physics package for constraints and contacts.
- A trait-object solver abstraction (`dyn` is not available in Blood) or pluggable external linear
  solvers.
- Units or dimensional analysis.

## Reproducing the audits

The pre-0.4.0 audits and prototypes are recorded in the conversation history; the release tags
`v0.2.0`, `v0.3.0` and `v0.4.0` pin the audited states. The stiff spike is available at
`feat/stiff-spike` (pushed to origin).
