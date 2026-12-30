# sim

Continuous-time simulation for [Blood](https://blood-lang.org): fixed-step ODE integrators, an
adaptive Dormand-Prince 5(4) solver, and symplectic particle mechanics.

Pure Blood, `caps: []`, zero FFI, zero `unsafe`. The only dependency is the first-party `math`
package (for `DVec2`, `DVec3`, `Vec2` and `Vec3`).

Built and tested with Blood `0.0.28`.

## What's inside

| File | Exports |
| --- | --- |
| `space.blood` | `Space` trait; impls for `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`, `math.Vec3` |
| `ode.blood` | `euler_step`, `midpoint_step`, `rk4_step` for `y' = f(t, y)` |
| `adaptive.blood` | `Options`, `Step<S>`, `rk45_step`, `Report<S>`, `rk45` |
| `mechanics.blood` | `Particle<S>`, `Particle.at`, `Particle.new`, `Particle.derivative`, `Particle.kinetic_energy`, `symplectic_euler_step`, `velocity_verlet_step` |

Every stepper is generic over any `S: sim.Space + Copy`, so the same code advances a scalar, a 2D
or 3D `math` double-precision vector, a single-precision game vector, or your own state type.

```blood
pub trait Space {
    fn zero() -> Self
    fn add(a: Self, b: Self) -> Self
    fn sub(a: Self, b: Self) -> Self
    fn scale(a: Self, s: f64) -> Self
    fn norm(a: Self) -> f64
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

Dormand-Prince 5(4) with embedded error estimate, step-size control and rejection.

```blood
fn decay(t: f64, y: f64) -> f64 { -y }

let options = sim.Options { rtol: 1.0e-10, atol: 1.0e-12, ..sim.Options.default() }
let report = sim.rk45(decay, 0.0, 1.0, 5.0, options)
// report.state  -> state at report.t
// report.t      -> 5.0 unless report.exhausted
// report.steps, report.rejected, report.dt_next, report.exhausted
```

- `sim.rk45_step(f, t, y, dt, options) -> sim.Step<S>` performs one attempt and returns
  `{ state, error, dt_next }`; `error <= 1.0` accepts it (`step.accepted()`).
- `sim.rk45(f, t0, y0, t1, options) -> sim.Report<S>` drives the step from `t0` to `t1`, starting
  at `(t1 - t0) / 100` (capped by `dt_max`) and stopping early with `exhausted = true` after
  `max_steps` attempts.
- `sim.Options`: `rtol = 1e-6`, `atol = 1e-9`, `dt_max = 0.0` (no cap beyond the interval),
  `max_steps = 100_000`.
- The error measure is the Euclidean norm of the embedded error divided by
  `atol + rtol * max(|y|, |y_next|)` (global scaling, not per-component).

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

- `sim.symplectic_euler_step(a, t, p, dt)` — semi-implicit Euler; first order, bounded energy
  error on oscillators.
- `sim.velocity_verlet_step(a, t, p, dt)` — second order, time-reversible; energy stays on a
  bounded shell. Use it when acceleration depends only on position and time.
- For drag or other velocity-dependent forces, pass a `Particle<S>` field to `rk4_step` and build
  the derivative with `p.derivative(acc)`:

```blood
fn damped(t: f64, p: sim.Particle<f64>) -> sim.Particle<f64> {
    p.derivative(-p.pos - p.vel) // x'' = -x - v
}

let p = sim.rk4_step(damped, 0.0, sim.Particle.at(1.0), 0.001)
```

- `p.kinetic_energy(mass)` returns `mass * |v|^2 / 2`.

## Semantics and limits

- `rk45` requires finite `t0`, `t1`, `rtol`, `atol` and `dt_max`, with `t1 >= t0`, `rtol > 0`,
  `atol > 0`, `dt_max >= 0` and `max_steps > 0`; violating a `requires` traps
  (`requires_violation`). `t1 == t0` returns `y0` with zero steps.
- `rk45_step` is forward-only: it requires finite `t`, finite `dt > 0`, and finite positive
  `rtol`/`atol`; violations trap (`requires_violation`).
- If the derivative returns NaN or infinity, every attempt is rejected; `rk45` shrinks the step
  until it stalls and returns `exhausted = true` (`steps == 0`, `t` unchanged) without hanging.
  `exhausted` is also set when `max_steps` attempts are used up.
- `rk45` recomputes the first stage of each step (no FSAL reuse), so a step costs 7 derivative
  evaluations.
- `velocity_verlet_step` and `symplectic_euler_step` assume `a(t, x)`; velocity-dependent forces
  belong in `rk4_step`.
- Fixed-step loops, event detection, root finding, constraints, implicit/stiff solvers and
  multi-body force assembly are not included yet.

## Using it

Blood has no central registry: add the package straight from this repository's `v0.1.0` tag:

```sh
blood pkg add github:liulawrence2002/blood-sim@v0.1.0 --name sim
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
`adaptive_tests.blood`) and cover convergence order, exact solutions, symplectic energy
behaviour, time reversibility, a circular orbit, velocity-dependent drag, step-size adaptation,
`dt_max`, rejection and exhaustion.

## License

MIT
