# sim

Continuous-time simulation for [Blood](https://blood-lang.org): fixed-step ODE integrators, an
adaptive Dormand-Prince 5(4) solver with per-component error control, FSAL reuse, quartic dense
output and terminal event location, an accepted-step observer, forward and backward time,
symplectic particle mechanics (including fourth-order Yoshida) and Hermite interpolation.

Pure Blood, `caps: []`, zero FFI, zero `unsafe`, and every step and driver loop allocates
nothing. The only dependency is the first-party `math` package (for `DVec2`, `DVec3`, `Vec2` and
`Vec3`).

Built and tested with Blood `0.0.28`.

## What's inside

| File | Exports |
| --- | --- |
| `space.blood` | `Space` trait (with per-component `scaled_error`); impls for `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`, `math.Vec3` |
| `ode.blood` | `euler_step`, `midpoint_step`, `rk4_step` for `y' = f(t, y)` |
| `adaptive.blood` | `Options`, `Dense<S>` (`Dense.eval`), `Step<S>` (`Step.accepted`), `rk45_step`, `Report<S>`, `rk45` |
| `events.blood` | `Direction`, `EventOptions`, `EventHit<S>`, `EventReport<S>`, `locate_event`, `rk45_event` |
| `observe.blood` | `rk45_each` (accepted-step observer and trajectory recorder) |
| `mechanics.blood` | `Particle<S>` (`pos`, `vel`), `Particle.at/new/derivative/kinetic_energy/hermite`, `symplectic_euler_step`, `velocity_verlet_step`, `yoshida4_step` |

Every stepper is generic over any `S: sim.Space + Copy`, so the same code advances a scalar, a 2D
or 3D `math` double-precision vector, a single-precision game vector, or your own state type.

```blood
pub trait Space {
    fn zero() -> Self
    fn add(a: Self, b: Self) -> Self
    fn sub(a: Self, b: Self) -> Self
    fn scale(a: Self, s: f64) -> Self
    fn norm(a: Self) -> f64
    fn scaled_error(err: Self, y: Self, y_next: Self, rtol: f64, atol: f64) -> f64
}
```

`Particle<S>` is itself a `Space`, so `Particle<S>` works with every first-order stepper too
(`rk4_step`, `midpoint_step`, `euler_step`, `rk45`, `rk45_each`, `rk45_event`, `locate_event`).

## Fixed-step ODEs (`y' = f(t, y)`)

| Function | Order | Derivative calls per step |
| --- | --- | --- |
| `sim.euler_step(f, t, y, dt)` | 1 | 1 |
| `sim.midpoint_step(f, t, y, dt)` | 2 | 2 |
| `sim.rk4_step(f, t, y, dt)` | 4 | 4 |

The derivative is a plain function or non-capturing closure `(f64, S) -> S`. Positive `dt` steps
forward in time, negative `dt` backward:

```blood
fn decay(t: f64, y: f64) -> f64 { -y }

let y = loop (i: u64 = 0, y: f64 = 1.0) {
    if i == 100u64 { break y }
    continue(i + 1u64, sim.rk4_step(decay, i.to_f64() * 0.01, y, 0.01))
}
// y is within 1e-8 of exp(-1)
```

Vector states use the same call. One RK4 step of a rotation about +Z:

```blood
fn spin(t: f64, y: math.DVec3) -> math.DVec3 { math.DVec3.new(-y.y, y.x, 0.0) }

let y = sim.rk4_step(spin, 0.0, math.DVec3.new(1.0, 0.0, 0.0), 0.001)
```

## Adaptive integration (`rk45`)

Dormand-Prince 5(4) with component-wise error control, step-size rejection, FSAL reuse and
quartic dense output. Forward when `t1 >= t0`, backward when `t1 < t0`.

```blood
fn decay(t: f64, y: f64) -> f64 { -y }

let options = sim.Options { rtol: 1.0e-10, atol: 1.0e-12, ..sim.Options.default() }
let report = sim.rk45(decay, 0.0, 1.0, 5.0, options)
// report.state  -> state at report.t
// report.t      -> 5.0 unless report.exhausted
// report.steps, report.rejected, report.dt_next (signed), report.exhausted
```

- `sim.rk45_step(f, t, y, dt, options) -> sim.Step<S>` performs one attempt of signed size `dt`
  and returns `{ state, error, dt_next, dense }`; `error <= 1.0` accepts it (`step.accepted()`).
  `dt` must be finite and nonzero, positive forward and negative backward.
- **Error control is per component** (`Space.scaled_error`): each component is divided by its own
  `atol + rtol * max(|y|, |y_next|)`, then combined by RMS for vectors (and `max` of the position
  and velocity measures for `Particle`). A tiny component next to a huge one still gets its own
  tolerance.
- **Dense output**: `step.dense` is a quartic interpolant over the attempt (`Dense.eval(theta)`,
  `theta` in `[0, 1]`, error `O(dt^5)`):

```blood
let step = sim.rk45_step(decay, 0.0, 1.0, 0.2, options)
let start = step.dense.eval(0.0)   // returns y0
let middle = step.dense.eval(0.5)  // state at t = 0.1
let end = step.dense.eval(1.0)     // matches step.state up to rounding (the two sums group differently)
let after = step.dense.eval(1.5)   // theta outside [0, 1] extrapolates
```

  The interpolant is populated for every attempt, accepted or rejected; it is not a new step.

- `sim.rk45(f, t0, y0, t1, options) -> sim.Report<S>` drives the step from `t0` to `t1`. The first
  step magnitude is `options.dt0` when positive, otherwise `|t1 - t0| / 100` (or one whole-interval
  step when that cannot advance `t0`), capped by `dt_max`. Accepted steps reuse the last derivative
  evaluation as the next first stage (FSAL), so after the initial evaluation each accepted step
  costs six new calls to `f`. It stops early with `exhausted = true` if `max_steps` attempts are
  used up or the step stalls.
- **Backward time**: `sim.rk45(f, 1.0, std.f64.E, 0.0, options)` integrates back to `0.0`, with
  negative `dt_next` in the report and in `rk45_step` results.
- `sim.Options` defaults: `rtol = 1e-6`, `atol = 1e-9`, `dt_max = 0.0` (no cap beyond the
  interval), `dt0 = 0.0` (automatic), `max_steps = 100_000`.

## Events (`rk45_event`, `locate_event`)

Stop at the first zero crossing of an event function `g(t, y)`, located on the dense output:

```blood
fn cannon(t: f64, s: math.DVec2) -> math.DVec2 { math.DVec2.new(s.y, -0.5) } // x'' = -0.5
fn ground(t: f64, s: math.DVec2) -> f64 { s.x }                              // x = 0

let opts = sim.Options { rtol: 1.0e-10, atol: 1.0e-12, ..sim.Options.default() }
let report = sim.rk45_event(
    cannon, ground, 0.0, math.DVec2.new(0.0, 10.0), 100.0, opts,
    sim.EventOptions { direction: sim.Direction.Falling, ..sim.EventOptions.default() },
)
// report.found == true, report.t ~= 40.0, report.state ~= (0, -10), report.g ~= 0
```

- `Direction`: `Any`, `Rising` (negative to positive), `Falling` (positive to negative).
- `EventOptions`: `direction = Any`, `tol = 1e-12` (absolute time width of the bisection bracket,
  not a bound on event-time error), `max_iter = 80`.
- `EventReport<S>`: `{ state, t, g, steps, rejected, dt_next, found, exhausted }`. Without a
  crossing it matches `rk45`; when an event fires, `state` is the dense-output state at the root,
  not an extra integration step, and `dt_next` comes from the bracketing attempt.
- `sim.locate_event(dense, event, t, dt, event_options) -> Option<EventHit<S>>` locates the first
  qualifying zero inside one `Dense` step (`EventHit { t, state, g }`); `locate_event` also works
  on dense steps from backward `rk45_step` calls, while `rk45_event` itself is forward-only.
- Limitations: zeros at `t0` are not reported (`g(t0, y0) == 0` is suppressed); crossings are
  detected from endpoint signs, so an even number of roots inside one step can be missed (bound
  step size with `dt_max` for oscillatory `g`); event-time accuracy is limited by the `O(dt^5)`
  dense interpolant; rejected attempts do not call `event`; there is no state reset or continuous
  callback yet.

## Recording accepted steps (`rk45_each`)

```blood
let times: Vec<f64> = []
let values: Vec<f64> = []
let report = sim.rk45_each(decay, 0.0, 1.0, 1.0, options) { t, y =>
    times.push(t)
    values.push(y)
}
// times[0] == 0.0, then one sample per accepted step, ending at 1.0
```

`on_step(t, y)` is called once at `t0` and after every accepted step (rejected attempts are not
reported). It is an inline closure or named function; it cannot fail. With a no-op observer the
driver allocates nothing and matches `rk45`. Forward or backward.

## Particle mechanics (`x'' = a(t, x)`)

```blood
fn gravity(t: f64, x: math.DVec2) -> math.DVec2 {
    let r = x.length()
    x.scale(-1.0 / (r * r * r))
}

let start = sim.Particle.new(math.DVec2.new(1.0, 0.0), math.DVec2.new(0.0, 1.0))
let dt = std.f64.TAU / 4000.0
let orbit = loop (i: u64 = 0, p: sim.Particle<math.DVec2> = start) {
    if i == 4000u64 { break p }
    continue(i + 1u64, sim.velocity_verlet_step(gravity, i.to_f64() * dt, p, dt))
}
// after one period: orbit.pos is within 1e-3 of (1, 0) and energy stays near -0.5
```

| Stepper | Order | Acceleration calls per step | Notes |
| --- | --- | --- | --- |
| `sim.symplectic_euler_step(a, t, p, dt)` | 1 | 1 | Semi-implicit Euler; bounded energy oscillation on oscillators |
| `sim.velocity_verlet_step(a, t, p, dt)` | 2 | 2 | Time-reversible; the default for position-dependent forces |
| `sim.yoshida4_step(a, t, p, dt)` | 4 | 4 | Yoshida composition of three Verlet substeps; much smaller energy envelope |

All three are symplectic and require `a(t, x)` only. For drag or other velocity-dependent forces,
pass a `Particle<S>` field to `rk4_step` (or `rk45`) and build the derivative with
`p.derivative(acc)`:

```blood
fn damped(t: f64, p: sim.Particle<f64>) -> sim.Particle<f64> {
    p.derivative(-p.pos - p.vel) // x'' = -x - v
}

let p = sim.rk4_step(damped, 0.0, sim.Particle.at(1.0), 0.001)
```

- **Hermite interpolation** between two consecutive states (`t0` and `t0 + dt`) for rendering or
  sampling between fixed steps:

```blood
let between = p0.hermite(p1, dt, 0.5) // u = 0.5 -> halfway between the states
```

  It uses position and velocity at both ends, is exact for constant acceleration, and returns
  both interpolated `pos` and `vel`. For smooth motion the position error is `O(dt^4)`; the
  velocity error is `O(dt^3)` in general (`O(dt^4)` at `u = 0.5` by symmetry). `dt` may be
  negative but must be nonzero; `u` outside `[0, 1]` extrapolates.
- `p.kinetic_energy(mass)` returns `mass * |v|^2 / 2`.

## Semantics and limits

- `rk45`, `rk45_each` and `rk45_event` require finite `t0`, `t1`, `t1 - t0`, `rtol`, `atol`,
  `dt_max` and `dt0`, with `rtol > 0`, `atol > 0`, `dt_max >= 0`, `dt0 >= 0` and `max_steps > 0`;
  violations trap (`requires_violation`). Finite endpoints whose difference overflows (`t1 - t0`
  infinite) are rejected by that rule instead of burning `max_steps` attempts.
- `rk45_step` requires finite `t`, finite nonzero `dt`, and finite positive `rtol`/`atol`.
  `Particle.hermite` requires `dt != 0`. Event options require finite positive `tol` and positive
  `max_iter`.
- `t1 == t0` returns `y0` with zero steps and does not call `f` (`rk45_each` still calls the
  observer once at `t0`).
- If `f` returns NaN or infinity, every attempt is rejected; the driver shrinks the step until it
  stalls and returns `exhausted = true` without hanging. If `f` is non-finite from the start,
  `steps == 0` and `t` is unchanged; if `f` turns non-finite mid-run, the run stalls at the last
  accepted state (`t` unchanged from there, `steps > 0`).
- Suggested steps stay finite when finite inputs overflow the controller (`dt_next` is capped at
  `±std.f64.MAX`), and the automatic first step falls back to the whole interval when `span / 100`
  cannot advance `t0`.
- `velocity_verlet_step`, `symplectic_euler_step` and `yoshida4_step` assume `a(t, x)`;
  velocity-dependent forces belong in `rk4_step` or `rk45`.
- Not included yet: state-reset / continuous events, DOP853 or other higher-order pairs, PI
  step-size control and an automatic initial-step heuristic, implicit/stiff solvers, multi-body
  force assembly, trajectory recording in a single buffer, and `nfev`/stop-reason diagnostics.

## Comparison with other ecosystems

Researched against SciPy `solve_ivp` (`RK45`, `DOP853`, `Radau`, `BDF`, `LSODA`, events, dense
output, backward), Rust `ode_solvers` (`Rk4`, `Dopri5`, `Dop853`, dense output, PI controller,
output models), Boost.Odeint (fixed/adaptive steppers, observers, integraters, symplectic Euler,
RKN), Julia `DifferentialEquations.jl` (large solver suite, callbacks, dense output, saveat) and
SUNDIALS CVODE/ARKODE (stiff multistep/implicit, rootfinding).

| Capability | `sim` v0.3.0 | SciPy / Rust `ode_solvers` / odeint / DiffEq |
| --- | --- | --- |
| Fixed-step RK | Euler, midpoint, RK4 | RK4, higher orders |
| Adaptive non-stiff | DOPRI5 (5(4)) | RK45/DOPRI5, DOP853, Cash-Karp, Tsit5/Vern |
| Per-component tolerances | yes | yes (array `atol`) |
| Dense output | quartic (DOPRI5), cubic Hermite (particles) | yes (orders 4-7) |
| FSAL reuse | yes | yes |
| Events / root finding | terminal events with direction on dense output | SciPy events, DiffEq callbacks, CVODE rootfinding |
| Output / observer | `rk45_each`, `locate_event` | `t_eval`, observers, `integrate_times`, `saveat` |
| Backward integration | yes | yes |
| Symplectic particle steppers | symplectic Euler, Verlet, Yoshida-4 | odeint symplectic Euler/RKN; DiffEq symplectic |
| Stiff / implicit | no (roadmap) | Radau, BDF, Rosenbrock, CVODE |
| Allocation-free steps | yes (verified with `@budget`) | depends on state type |

Next steps, in priority order: PI step-size controller and Hairer initial-step heuristic, DOP853
(order 8 with order-7 dense output), state-reset/continuous event callbacks, stiff implicit
solvers, and diagnostics (`nfev`, stop reason).

## Using it

Blood has no central registry: add the package straight from this repository's `v0.3.0` tag:

```sh
blood pkg add github:liulawrence2002/blood-sim@v0.3.0 --name sim
```

(`--name sim` is needed because the repository name `blood-sim` differs from the package name.)
If your own code names `math.DVec2`, `math.DVec3`, `math.Vec2` or `math.Vec3` (as several
examples above do), also add the `math` package to your project:

```sh
blood pkg add math
```

For a local checkout, both packages must be workspace members declared together in a
`workspace.blood` at their common parent:

```blood
Workspace { members: ["simulation", "my-app"] }
```

Then, from `my-app`, run `blood pkg add ../simulation`.

## Development

```sh
blood check
blood test
blood lint
```

Tests live in `*_tests.blood` (`ode_tests.blood`, `mechanics_tests.blood`,
`adaptive_tests.blood`, `events_tests.blood`, `observe_tests.blood`): 53 tests covering
convergence order of every stepper (Euler, midpoint, RK4, DOPRI5, symplectic Euler, Verlet,
Yoshida-4, and Hermite position/velocity), exact solutions, symplectic energy envelopes, time
reversibility including time-dependent forcing, a circular orbit, velocity-dependent drag,
multi-scale per-component tolerances, dense-output accuracy and extrapolation, `dt0`/`dt_max`
and default first steps, rejection and exhaustion, backward integration, event location and
direction filtering, the observer, overflow/subnormal span handling, non-finite derivatives,
zero-allocation budgets, and Hermite interpolation.

## License

MIT
