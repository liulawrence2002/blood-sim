# sim

Continuous-time simulation for [Blood](https://blood-lang.org): fixed-step ODE integrators, an
adaptive Dormand-Prince 5(4) solver with quartic dense output and FSAL reuse, higher-order
symplectic particle mechanics, and Hermite interpolation.

Pure Blood, `caps: []`, zero FFI, zero `unsafe`, and every step allocates nothing. The only
dependency is the first-party `math` package (for `DVec2`, `DVec3`, `Vec2` and `Vec3`).

Built and tested with Blood `0.0.28`.

## What's inside

| File | Exports |
| --- | --- |
| `space.blood` | `Space` trait (with per-component `scaled_error`); impls for `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`, `math.Vec3` |
| `ode.blood` | `euler_step`, `midpoint_step`, `rk4_step` for `y' = f(t, y)` |
| `adaptive.blood` | `Options`, `Dense<S>`, `Step<S>`, `rk45_step`, `Report<S>`, `rk45` |
| `mechanics.blood` | `Particle<S>`, `Particle.at/new/derivative/kinetic_energy/hermite`, `symplectic_euler_step`, `velocity_verlet_step`, `yoshida4_step` |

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

`Particle<S>` is itself a `Space`, so `Particle<S>` works with every first-order stepper too.

## Fixed-step ODEs (`y' = f(t, y)`)

| Function | Order | Derivative calls per step |
| --- | --- | --- |
| `sim.euler_step(f, t, y, dt)` | 1 | 1 |
| `sim.midpoint_step(f, t, y, dt)` | 2 | 2 |
| `sim.rk4_step(f, t, y, dt)` | 4 | 4 |

The derivative is a plain function or non-capturing closure `(f64, S) -> S`:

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
quartic dense output.

```blood
fn decay(t: f64, y: f64) -> f64 { -y }

let options = sim.Options { rtol: 1.0e-10, atol: 1.0e-12, ..sim.Options.default() }
let report = sim.rk45(decay, 0.0, 1.0, 5.0, options)
// report.state  -> state at report.t
// report.t      -> 5.0 unless report.exhausted
// report.steps, report.rejected, report.dt_next, report.exhausted
```

- `sim.rk45_step(f, t, y, dt, options) -> sim.Step<S>` performs one attempt and returns
  `{ state, error, dt_next, dense }`; `error <= 1.0` accepts it (`step.accepted()`).
- **Error control is per component** (`Space.scaled_error`): each component is divided by its own
  `atol + rtol * max(|y|, |y_next|)`, then combined by RMS for vectors (and `max` of the position
  and velocity measures for `Particle`). A tiny component next to a huge one still gets its own
  tolerance.
- **Dense output**: `step.dense` is a quartic interpolant over the attempt (`Dense.eval(theta)`,
  `theta` in `[0, 1]`, error `O(dt^5)`):

```blood
let step = sim.rk45_step(decay, 0.0, 1.0, 0.2, options)
let start = step.dense.eval(0.0)   // same as y0
let middle = step.dense.eval(0.5)  // state at t = 0.1
let end = step.dense.eval(1.0)     // same as step.state
```

- `sim.rk45(f, t0, y0, t1, options) -> sim.Report<S>` drives the step from `t0` to `t1`. The first
  step is `options.dt0` when positive, otherwise `(t1 - t0) / 100`, capped by `dt_max`. Accepted
  steps reuse the last derivative evaluation as the next first stage (FSAL), so after the initial
  evaluation each accepted step costs six new calls to `f`. It stops early with `exhausted = true`
  if `max_steps` attempts are used up or the step stalls.
- `sim.Options`: `rtol = 1e-6`, `atol = 1e-9`, `dt_max = 0.0` (no cap beyond the interval),
  `dt0 = 0.0` (automatic), `max_steps = 100_000`.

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
pass a `Particle<S>` field to `rk4_step` and build the derivative with `p.derivative(acc)`:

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

  It uses position and velocity at both ends, is exact for constant acceleration, fourth-order
  accurate for smooth motion, and yields both interpolated `pos` and `vel`.
- `p.kinetic_energy(mass)` returns `mass * |v|^2 / 2`.

## Semantics and limits

- `rk45` requires finite `t0`, `t1`, `rtol`, `atol`, `dt_max` and `dt0`, with `t1 >= t0`,
  `rtol > 0`, `atol > 0`, `dt_max >= 0`, `dt0 >= 0` and `max_steps > 0`; violations trap
  (`requires_violation`). `t1 == t0` returns `y0` with zero steps and does not call `f`.
- `rk45_step` is forward-only: it requires finite `t`, finite `dt > 0`, and finite positive
  `rtol`/`atol`; violations trap. `Particle.hermite` requires `dt != 0`.
- If the derivative returns NaN or infinity, every attempt is rejected; `rk45` shrinks the step
  until it stalls and returns `exhausted = true` (`steps == 0`, `t` unchanged) without hanging.
  `exhausted` is also set when `max_steps` attempts are used up.
- `velocity_verlet_step`, `symplectic_euler_step` and `yoshida4_step` assume `a(t, x)`;
  velocity-dependent forces belong in `rk4_step`.
- Not included yet: event detection / root finding, fixed-step trajectory recording, DOP853 or
  other higher-order embedded pairs, implicit/stiff solvers (Radau, BDF, Rosenbrock), backward
  time integration in `rk45`, PI step-size control, multi-body force assembly.

## Comparison with other ecosystems

Researched against SciPy `solve_ivp` (`RK45`, `DOP853`, `Radau`, `BDF`, `LSODA`, events, dense
output), Rust `ode_solvers` (`Rk4`, `Dopri5`, `Dop853`, dense output), Boost.Odeint (fixed and
adaptive steppers, Symplectic Euler, RKN), Julia `DifferentialEquations.jl` (large solver suite,
callbacks, dense output) and SUNDIALS CVODE/ARKODE (stiff multistep/implicit).

| Capability | `sim` | SciPy / Rust `ode_solvers` / odeint / DiffEq |
| --- | --- | --- |
| Fixed-step RK | Euler, midpoint, RK4 | RK4, higher orders |
| Adaptive non-stiff | DOPRI5 (5(4)) | RK45/DOPRI5, DOP853, Cash-Karp, Tsit5/Vern |
| Per-component tolerances | yes | yes (array `atol`) |
| Dense output | quartic (DOPRI5), cubic Hermite (particles) | yes (orders 4-7) |
| FSAL reuse | yes | yes |
| Symplectic particle steppers | symplectic Euler, Verlet, Yoshida-4 | odeint symplectic Euler/RKN; DiffEq symplectic |
| Events / callbacks | no (roadmap) | yes |
| Stiff / implicit | no (roadmap) | Radau, BDF, Rosenbrock, CVODE |
| Backward integration | no (roadmap) | yes |
| Allocation-free steps | yes (verified with `@budget`) | depends on state type |

Next steps, in priority order: event detection built on the dense output, DOP853 (order 8) for
tight tolerances, stiff implicit solvers, backward time, and PI step-size control.

## Using it

Blood has no central registry: add the package straight from this repository's `v0.2.0` tag:

```sh
blood pkg add github:liulawrence2002/blood-sim@v0.2.0 --name sim
```

(`--name sim` is needed because the repository name `blood-sim` differs from the package name.)

For a local checkout next to your project:

```sh
blood pkg add ../simulation
```

## Development

```sh
blood check
blood test
blood lint
```

Tests live in `*_tests.blood` (`ode_tests.blood`, `mechanics_tests.blood`,
`adaptive_tests.blood`): 27 tests covering convergence order of every stepper, exact solutions,
symplectic energy behaviour, time reversibility, a circular orbit, velocity-dependent drag,
multi-scale per-component tolerances, dense-output accuracy, `dt0`/`dt_max`, rejection,
exhaustion, a zero-allocation step budget, and Hermite interpolation.

## License

MIT
