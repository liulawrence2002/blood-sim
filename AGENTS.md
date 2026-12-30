This is a Blood package (`package.blood` + `.blood` files): `sim`, continuous-time simulation.

Run `blood guide` for syntax/laws, `blood guide std` for typed stdlib signatures, and `blood guide list` for all topics.
Run `blood check` and `blood test` after edits; run `blood lint` before finishing (both auto-sync disk).
The package depends on first-party `math` (locked in `package.lock`, `blood pkg update` after a compiler bump).

Layout:
- `space.blood` — `Space` trait (`zero/add/sub/scale/norm/scaled_error`) and impls for `f64`, `f32`, `math.DVec2/DVec3/Vec2/Vec3`.
- `ode.blood` — fixed-step `euler_step`, `midpoint_step`, `rk4_step`.
- `adaptive.blood` — Dormand-Prince 5(4): `Options` (rtol/atol/dt_max/dt0/max_steps), `Dense<S>`, `Step<S>`, `rk45_step`, `Report<S>`, `rk45`. Driver supports forward and backward time, reuses k7 as the next k1 (FSAL), caps `dt_next`, and falls back to a whole-interval first step on subnormal/narrow spans. Dense output uses Shampine's quartic weights.
- `events.blood` — terminal events on dense output: `Direction`, `EventOptions`, `EventHit<S>`, `EventReport<S>`, `locate_event`, `rk45_event` (forward only). Reuses private `rk45_attempt`, `first_step`, `cap_step`, `finite` from `adaptive.blood`.
- `observe.blood` — `rk45_each`: accepted-step observer (forward/backward) built on the same private helpers.
- `mechanics.blood` — `Particle<S>` (`pos`/`vel`, a `Space`; scaled error is max of position and velocity measures), `Particle.at/new/derivative/hermite/kinetic_energy`, `symplectic_euler_step`, `velocity_verlet_step`, `yoshida4_step`. Hermite: position `O(dt^4)`, velocity `O(dt^3)` off center.
- `*_tests.blood` — hermetic tests in `namespace sim.tests`; shared `near` lives in `ode_tests.blood`, shared field helpers (`exp_field`, `oscillator_field`, `harmonic_accel`, `harmonic_field`, `forced_accel`) are visible across test files.

Style notes:
- Integrators are generic over `S: Space + Copy`; use method syntax on `Space` values
  (`y.add(k.scale(dt))`, `err.scaled_error(y, y_next, rtol, atol)`) inside generic code.
- Non-capturing named functions are the easiest derivative arguments; closures in call
  argument position work when their parameter types are pinned by the surrounding call.
- Loop state and borrowed fields moved into returned structs need `.clone()`.
- `requires` clauses may only use plain comparisons/arithmetic on `f64` (not `std.f64.is_finite`); use the private `finite(x)` helper in `adaptive.blood`.
- Public surface is documented in README.md and with `///` comments; keep new public items documented and tested through observable behavior.
