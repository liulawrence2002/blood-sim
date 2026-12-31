This is a Blood package (`package.blood` + sources in `src/`): `sim`, continuous-time simulation.
The repository root is a workspace (`workspace.blood`) with members `"."` (sim) and `"examples"`.

Run `blood guide` for syntax/laws, `blood guide std` for typed stdlib signatures, and `blood guide list` for all topics.
Run `blood check` and `blood test` after edits; run `blood lint` before finishing (both auto-sync disk).
The package depends on first-party `math` (locked in `package.lock`, `blood pkg update` after a compiler bump).

Layout:
- `package.blood` — library package `sim`, `src: "src"`, version from CHANGELOG.
- `workspace.blood` — members: `.` and `examples`.
- `src/space.blood` — `Space` trait (`zero/add/sub/scale/norm/scaled_error`) and impls for `f64`, `f32`, `math.DVec2/DVec3/Vec2/Vec3`.
- `src/ode.blood` — fixed-step `euler_step`, `midpoint_step`, `rk4_step`.
- `src/adaptive.blood` — Dormand-Prince 5(4): `Options` (rtol/atol/dt_max/dt0/max_steps/pi), `Dense<S>`, `Step<S>`, `rk45_step`, `Report<S>`, `StopReason`, `rk45`. PI/I controller (`step_factor`), Hairer-style automatic first step (`first_step` returning `FirstStep { dt, probes }`), FSAL reuse via `rk45_attempt(f, t, y, h, k1, options, err_prev)`, forward/backward time, finite `dt_next` cap, immediate `NonFinite` stop, exact `nfev`.
- `src/dop853.blood` — Dormand-Prince 8(5,3): `Dense853<S>`, `Step853<S>`, `rk853_step`, `rk853`, `rk853_each`, `rk853_times`. Coefficients generated and bit-verified against SciPy (`dop853_coefficients.py`, pinned in header); reuses `Options`, `Report`, `first_step`, `cap_step`, `finite`; exponent `-1/8` plus PI when `options.pi`. `rk853_times` adds three dense-stage calls to `nfev` only on steps covering an interior requested time.
- `src/stiff.blood` — `InnerProduct` (`dot`, `krylov_tolerance()`/`fd_relative()` precision hints with single-precision overrides, required `jvp` hook with public `finite_difference_jvp` helper and right `precondition`/`apply_preconditioner` hooks with full shifted-system inverse preconditioning for built-in vectors), `Implicit<M>` (`factor` returns `(Option<M>, calls)`), `ROS23_D`, `ROS23_E32`, `Ros23Step<S>`, `ros23_step`, `ros23` (direct factor for `f64`/`f32`/`DVec2`/`DVec3`/`Vec2`/`Vec3`), `ros23_jf_step`, `ros23_jf` (matrix-free BiCGSTAB for `InnerProduct` states). Shares `Options`/`Report`/`StopReason`/`nfev`/`first_step`/`cap_step`/PI controller; see `docs/STIFF.md`.
- `src/events.blood` — terminal events on dense output: `Direction` (time-based), `EventOptions` (`direction`/`tol`/`max_iter`/`probe`), `EventHit<S>`, `EventReport<S>` (with `stop`/`nfev`), `locate_event`, `rk45_event`, `locate_event853`, `rk853_event`. `rk45_event`, `rk853_event` and the locators support backward steps. DOP853 events add 3 dense-stage calls to `nfev` only for interior crossings; endpoint zeros use the accepted state. `crossed_step(g_start, g_end, direction, forward)` encodes the step-start-excluded/step-end-included rule.
- `src/hybrid.blood` — hybrid callbacks: `EventAction<S>`, `HybridReport<S>` (with `events`/`last_event`/`stop`/`nfev`), `rk45_hybrid` (single event), `rk45_hybrid2` and `rk45_hybrid3` (bounded multi-event drivers with independent per-event `Direction` and root-at-start probe state, callback `(index, hit)`, earliest-hit selection with lower-index ties). All support Continue/Stop/Reset, forward or backward, root-at-start probe from `EventOptions.probe` via dense output. `Direction` is defined in increasing time; backward runs encounter roots in decreasing time and a Reset caps signed step magnitude by the remaining interval. For more than three events, the documented product-event shape (`g_a * g_b`, `Direction.Any`, callback dispatch) remains.
- `src/dop853_hybrid.blood` — `rk853_hybrid`, `rk853_hybrid2`, `rk853_hybrid3`: DOP853 Continue/Stop/Reset callbacks (single and bounded 2/3-event) reusing `EventAction<S>`/`HybridReport<S>`, `Direction`, `EventOptions` (including `probe`) and backward/Reset semantics; loops like `rk853`/`rk853_each`, builds one shared `Dense853` per accepted step that needs any candidate crossing or root probe (+3 `nfev` once), and +1 on a `Reset` derivative re-evaluation.
- `src/observe.blood` — `rk45_each` (forward/backward accepted-step observer, same controllers/diagnostics as `rk45`).
- `src/times.blood` — `rk45_times` (dense sampling at sorted requested times, forward/backward; fails `std.Malformed { at }` on invalid/misordered times; same loop/diagnostics as `rk45_each` with no-op observer).
- `src/segments.blood` — `rk45_segments` and `rk853_segments` (per accepted step calls `on_segment(t, h, Dense<S>)` or `Dense853<S>`, forward/backward, contiguous signed segments ending at `t1`; no callbacks on rejection/zero span; same loop/diagnostics as `rk45_each`/`rk853_each`; `rk853_segments` builds `Dense853` per accepted segment, adding 3 `nfev` per accepted step).
- `src/mechanics.blood` — `Particle<S>` (`pos`/`vel`, a `Space`; scaled error is max of position and velocity measures), `Particle.at/new/derivative/hermite/kinetic_energy`, `symplectic_euler_step`, `velocity_verlet_step`, `yoshida4_step`. Hermite: position `O(dt^4)`, velocity `O(dt^3)` off center.
- `src/nbody.blood` — `Body<S>` (`mass`, `particle`), `Body.at/new`, `nbody_accel`, `nbody_step` (kick-drift-kick pairwise gravity, in-place), `nbody_energy`. Requires finite non-negative `g`/`softening`; zero-separation pairs with zero softening skipped; allocation-free.
- `src/bench.blood` — `bench_*` functions for `blood bench` (RK4, DOPRI5, DOP853, Verlet, Yoshida-4, N-body). Verify with `blood bench -k bench_ --samples 1 --warmup-ms 10 --min-ms 10`.
- `src/tests/*_tests.blood` — hermetic tests in `namespace sim.tests`. Shared helpers: `near` (ode_tests), `exp_field`/`oscillator_field`/`nan_field`/`inf_field`/`zero_field` (adaptive_tests), `harmonic_accel`/`harmonic_field`/`forced_accel` (mechanics_tests). Feature helpers are prefixed (`dop853_`, `hybrid_`, `nbody_`, `stiff_`).
- `examples/` — separate workspace member (`examples.orbit`, `examples.bounce`, `examples.lorenz`, `examples.nbody`, `examples.stiff`); run with `blood run examples.orbit.main` etc. Run examples after changing drivers.
- `examples/stiff.blood` — ROS23 vs DOPRI5 on Prothero-Robinson; run with `blood run examples.stiff.main`.
- `docs/` — ARCHITECTURE.md (shared helper contracts, invariants), COMPARISON.md, ROADMAP.md, STIFF.md (ROS23 method notes, measured table, limits), BENCHMARKS.md (recorded baseline, environment, optional compare workflow), benchmarks/ (committed baseline JSON), LOOP.md (autonomous loop protocol), ISSUES.md (issue ledger and run log). Update CHANGELOG.md and README.md for user-facing changes; follow docs/LOOP.md when running a goal-loop issue.
- Do not edit `feat/stiff-spike` from main work; its prototype is now promoted into `src/stiff.blood`.

Style notes:
- Integrators are generic over `S: Space + Copy`; use method syntax on `Space` values
  (`y.add(k.scale(dt))`, `err.scaled_error(y, y_next, rtol, atol)`) inside generic code.
- Non-capturing named functions are the easiest derivative arguments; closures in call
  argument position work when their parameter types are pinned by the surrounding call.
- Loop state and borrowed fields moved into returned structs need `.clone()`.
- `requires` clauses may only use plain comparisons/arithmetic on `f64` (not `std.f64.is_finite`); use the private `finite(x)` helper in `src/adaptive.blood`.
- Driver loops share `rk45_attempt(f, t, y, h, k1, options, err_prev)` and `first_step(f, t0, y0, t1, k0, options) -> FirstStep`; keep `nfev`, controller history and `stop` reasons consistent when changing them.
- Avoid `blood-lint.json` locally on non-NTFS drives (this repo's D: checkout cannot read it); default lint is clean.
- Public surface is documented in README.md and with `///` comments; keep new public items documented and tested through observable behavior.
