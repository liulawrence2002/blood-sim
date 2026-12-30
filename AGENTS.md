This is a Blood package (`package.blood` + `.blood` files): `sim`, continuous-time simulation.

Run `blood guide` for syntax/laws, `blood guide std` for typed stdlib signatures, and `blood guide list` for all topics.
Run `blood check` and `blood test` after edits; run `blood lint` before finishing (both auto-sync disk).
The package depends on first-party `math` (locked in `package.lock`, `blood pkg update` after a compiler bump).

Layout:
- `space.blood` — `Space` trait (`zero/add/sub/scale/norm/scaled_error`) and impls for `f64`, `f32`, `math.DVec2/DVec3/Vec2/Vec3`.
- `ode.blood` — fixed-step `euler_step`, `midpoint_step`, `rk4_step`.
- `adaptive.blood` — Dormand-Prince 5(4): `Options` (rtol/atol/dt_max/dt0/max_steps/pi), `Dense<S>`, `Step<S>`, `rk45_step`, `Report<S>`, `StopReason`, `rk45`. PI/I controller, Hairer-style automatic first step (returns `FirstStep { dt, probes }`), FSAL reuse, forward/backward time, finite `dt_next` cap, immediate `NonFinite` stop, exact `nfev`.
- `dop853.blood` — Dormand-Prince 8(5,3): `Dense853<S>`, `Step853<S>`, `rk853_step`, `rk853`. Coefficients generated and bit-verified against SciPy; reuses `Options`, `Report`, `first_step`, `cap_step`, `finite`; own exponent `-1/8` plus PI when `options.pi`.
- `events.blood` — terminal events on dense output: `Direction`, `EventOptions`, `EventHit<S>`, `EventReport<S>` (with `stop`/`nfev`), `locate_event`, `rk45_event` (forward only).
- `hybrid.blood` — hybrid callbacks: `EventAction<S>`, `HybridReport<S>` (with `stop`/`nfev`), `rk45_hybrid` (Continue/Stop/Reset, root-at-start probe via dense output).
- `observe.blood` — `rk45_each` (forward/backward accepted-step observer, same controllers/diagnostics as `rk45`).
- `mechanics.blood` — `Particle<S>` (`pos`/`vel`, a `Space`; scaled error is max of position and velocity measures), `Particle.at/new/derivative/hermite/kinetic_energy`, `symplectic_euler_step`, `velocity_verlet_step`, `yoshida4_step`. Hermite: position `O(dt^4)`, velocity `O(dt^3)` off center.
- `*_tests.blood` — hermetic tests in `namespace sim.tests`. Shared helpers: `near` (ode_tests), `exp_field`/`oscillator_field`/`nan_field`/`inf_field`/`zero_field` (adaptive_tests), `harmonic_accel`/`harmonic_field`/`forced_accel` (mechanics_tests). Feature helpers are prefixed (`dop853_`, `hybrid_`, `pi_`/existing).
- `STIFF_DESIGN.md` and a ROS23 prototype live on branch `feat/stiff-spike`, not in this package surface yet.

Style notes:
- Integrators are generic over `S: Space + Copy`; use method syntax on `Space` values
  (`y.add(k.scale(dt))`, `err.scaled_error(y, y_next, rtol, atol)`) inside generic code.
- Non-capturing named functions are the easiest derivative arguments; closures in call
  argument position work when their parameter types are pinned by the surrounding call.
- Loop state and borrowed fields moved into returned structs need `.clone()`.
- `requires` clauses may only use plain comparisons/arithmetic on `f64` (not `std.f64.is_finite`); use the private `finite(x)` helper in `adaptive.blood`.
- Driver loops share `rk45_attempt(f, t, y, h, k1, options, err_prev)` and `first_step(f, t0, y0, t1, k0, options) -> FirstStep`; keep `nfev` and controller history consistent when changing them.
- Public surface is documented in README.md and with `///` comments; keep new public items documented and tested through observable behavior.
