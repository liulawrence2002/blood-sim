# Roadmap

## Shipped

| Version | Highlights |
| --- | --- |
| 0.1.0 | `Space` trait, fixed-step Euler/midpoint/RK4, DOPRI5 step/driver, `Particle`, symplectic Euler, velocity Verlet |
| 0.2.0 | Per-component `scaled_error`, FSAL, quartic dense output, `Options.dt0`, Yoshida-4, Hermite interpolation, zero-allocation budget |
| 0.3.0 | Terminal event location (`locate_event`, `rk45_event`), observer `rk45_each`, backward time, span overflow/underflow fixes, behavior-based tests |
| 0.4.0 | PI controller (`Options.pi`), Hairer-style automatic first step, `StopReason` and exact `nfev`, DOP853 with degree-7 dense output, hybrid `EventAction` callbacks (`rk45_hybrid`) |
| 0.5.0 | Organized repository: `src/` and `src/tests/`, `examples/` workspace member, `docs/`, CI workflow, contributor guides; no public API change |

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
4. **Multi-body forces and buffered output.** Small N-body force assembly helpers over
   `[Body<S>]` and a caller-owned trajectory buffer / `rk45_times` sampler.
5. **Benchmarks.** Add `bench_*` entry points for `blood bench --save/--compare` around DOPRI5,
   DOP853, Verlet and Yoshida-4 to catch regressions.
6. **Hybrid robustness.** Multiple event functions, a configurable root-at-start probe or
   adaptive probe for short arcs (Zeno guard), and documented state-reset accuracy limits.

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
