# sim

[![CI](https://github.com/liulawrence2002/blood-sim/actions/workflows/ci.yml/badge.svg)](https://github.com/liulawrence2002/blood-sim/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Continuous-time simulation for [Blood](https://blood-lang.org): fixed-step ODE integrators, an
adaptive Dormand-Prince 5(4) solver with per-component error control, PI step-size control,
FSAL reuse, quartic dense output, terminal and hybrid event callbacks, an accepted-step observer,
forward and backward time, a high-order Dormand-Prince 8(5,3) solver with degree-7 dense output,
a stiff L-stable Rosenbrock solver (ROS23) with direct and matrix-free linear algebra, symplectic
particle mechanics (including fourth-order Yoshida), Hermite interpolation, requested-time dense
sampling and N-body gravity helpers.

Pure Blood, `caps: []`, zero FFI, zero `unsafe`, and every step and driver loop allocates
nothing. The only dependency is the first-party `math` package (for `DVec2`, `DVec3`, `Vec2` and
`Vec3`).

Built and tested with Blood `0.0.30`.

## What's inside

| Module (`src/`) | Exports |
| --- | --- |
| `space.blood` | `Space` trait (with per-component `scaled_error`); impls for `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`, `math.Vec3` |
| `ode.blood` | `euler_step`, `midpoint_step`, `rk4_step` for `y' = f(t, y)` |
| `adaptive.blood` | `Options`, `Dense<S>` (`Dense.eval`), `Step<S>` (`Step.accepted`), `rk45_step`, `Report<S>`, `StopReason`, `rk45` |
| `dop853.blood` | `Dense853<S>` (`eval`), `Step853<S>` (`accepted`), `rk853_step`, `rk853`, `rk853_each`, `rk853_times` |
| `dop853_hybrid.blood` | `rk853_hybrid`, `rk853_hybrid2`, `rk853_hybrid3` (DOP853 Continue/Stop/Reset callbacks and bounded multi-event drivers reusing `EventAction<S>`/`HybridReport<S>`) |
| `stiff.blood` | `InnerProduct`, `Implicit<M>`, `AdaptivePreconditioner<M>`, `ROS23_D`, `ROS23_E32`, `RODAS4_GAMMA`, `Ros23Dense<S>`, `Ros23Step<S>`, `ros23_step`, `ros23`, `ros23_each`, `ros23_times`, `ros23_jf_step`, `ros23_jf`, `ros23_jf_each`, `ros23_jf_times`, `ros23_ap_step`, `ros23_ap`, `ros23_ap_each`, `ros23_ap_times`, `rodas4_step`, `rodas4`, `rodas4_jf_step`, `rodas4_jf`, `rodas4_jf_each`, `rodas4_jf_times`, `rodas4_ap_step`, `rodas4_ap`, `rodas4_ap_each`, `rodas4_ap_times`, `RODAS5_GAMMA`, `rodas5_step`, `rodas5`, `rodas5_each`, `rodas5_times`, `rodas5_jf_step`, `rodas5_jf`, `rodas5_jf_each`, `rodas5_jf_times`, `rodas5_ap_step`, `rodas5_ap`, `rodas5_ap_each`, `rodas5_ap_times`, `bdf2`, `bdf2_each`, `bdf2_times`, `bdf2_jf`, `bdf2_jf_each`, `bdf2_jf_times`, `bdf2_ap`, `bdf2_ap_each`, `bdf2_ap_times` |
| `events.blood` | `Direction`, `EventOptions`, `EventHit<S>`, `EventReport<S>`, `locate_event`, `rk45_event`, `locate_event853`, `rk853_event`, `locate_event_ros23`, `ros23_event`, `ros23_jf_event`, `ros23_ap_event`, `rodas4_jf_event`, `rodas4_ap_event`, `rodas5_event`, `rodas5_jf_event`, `rodas5_ap_event`, `bdf2_event`, `bdf2_jf_event`, `bdf2_ap_event` |
| `hybrid.blood` | `EventAction<S>`, `HybridReport<S>`, `rk45_hybrid`, `rk45_hybrid2`, `rk45_hybrid3`, `ros23_hybrid`, `ros23_hybrid2`, `ros23_hybrid3`, `ros23_jf_hybrid`, `ros23_jf_hybrid2`, `ros23_jf_hybrid3`, `ros23_ap_hybrid`, `ros23_ap_hybrid2`, `ros23_ap_hybrid3`, `rodas4_hybrid`, `rodas4_hybrid2`, `rodas4_hybrid3`, `rodas4_jf_hybrid`, `rodas4_jf_hybrid2`, `rodas4_jf_hybrid3`, `rodas4_ap_hybrid`, `rodas4_ap_hybrid2`, `rodas4_ap_hybrid3`, `rodas5_hybrid`, `rodas5_hybrid2`, `rodas5_hybrid3`, `rodas5_jf_hybrid`, `rodas5_jf_hybrid2`, `rodas5_jf_hybrid3`, `rodas5_ap_hybrid`, `rodas5_ap_hybrid2`, `rodas5_ap_hybrid3` (continue, stop and state-reset callbacks, including bounded multi-event drivers and stiff dense-output hybrids) |
| `observe.blood` | `rk45_each` (accepted-step observer and trajectory recorder) |
| `times.blood` | `rk45_times` (dense-output sampling at requested times) |
| `segments.blood` | `rk45_segments`, `rk853_segments`, `ros23_segments`, `ros23_jf_segments`, `ros23_ap_segments`, `rodas4_segments`, `rodas4_jf_segments`, `rodas4_ap_segments`, `rodas5_segments`, `rodas5_jf_segments`, `rodas5_ap_segments`, `bdf2_segments`, `bdf2_jf_segments`, `bdf2_ap_segments` (per-step dense interpolant segments for buffering or plotting) |
| `mechanics.blood` | `Particle<S>` (`pos`, `vel`), `Particle.at/new/derivative/kinetic_energy/hermite`, `symplectic_euler_step`, `velocity_verlet_step`, `yoshida4_step`, `yoshida6_step` |
| `nbody.blood` | `Body<S>`, `Body.at/new`, `nbody_accel`, `nbody_step`, `nbody_energy` (pairwise gravity, softening, leapfrog) |
| `bench.blood` | `bench_*` entry points for `blood bench` |

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for how the modules share private helpers and
how the driver contracts fit together.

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
(`rk4_step`, `midpoint_step`, `euler_step`, `rk45`, `rk853`, `rk45_each`, `rk45_event`,
`rk45_hybrid`, `locate_event`).

## Repository layout

```text
blood-sim/
├── package.blood          # sim library package (sources in src/)
├── workspace.blood        # members: "." (sim) and "examples"
├── src/                   # library modules (namespace sim)
│   └── tests/             # hermetic tests (namespace sim.tests)
├── examples/              # runnable programs (own workspace member)
├── docs/                  # architecture, comparison, roadmap, benchmarks, protocol, ledger
├── README.md, CHANGELOG.md, CONTRIBUTING.md, AGENTS.md, LICENSE
└── .github/workflows/ci.yml
```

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

## Adaptive integration (`rk45`, order 5(4))

Dormand-Prince 5(4) with component-wise error control, PI step-size control, step-size rejection,
FSAL reuse and quartic dense output. Forward when `t1 >= t0`, backward when `t1 < t0`.

```blood
fn decay(t: f64, y: f64) -> f64 { -y }

let options = sim.Options { rtol: 1.0e-10, atol: 1.0e-12, ..sim.Options.default() }
let report = sim.rk45(decay, 0.0, 1.0, 5.0, options)
// report.state  -> state at report.t
// report.t      -> 5.0 unless report.exhausted
// report.steps, report.rejected, report.dt_next (signed), report.exhausted
// report.stop   -> StopReason (ReachedEnd, MaxSteps, Stalled, NonFinite, Event)
// report.nfev   -> exact number of calls to f
```

- `sim.rk45_step(f, t, y, dt, options) -> sim.Step<S>` performs one attempt of signed size `dt`
  and returns `{ state, error, dt_next, dense }`; `error <= 1.0` accepts it (`step.accepted()`).
  `dt` must be finite and nonzero, positive forward and negative backward.
- **Step-size control**: `Options.pi` (default `true`) uses the PI controller, damping step
  changes with the previous accepted error; `pi: false` restores the plain I-only controller.
  Rejected attempts reset controller history and do not update it. Both use safety `0.9`, clamp
  `[0.2, 5.0]` and error exponent `-0.2`.
- **Automatic first step**: when `Options.dt0 == 0.0`, a Hairer-style initial-step heuristic uses
  the derivative at `(t0, y0)` and one Euler probe evaluation to pick the first step (capped by
  `dt_max`, with a safe whole-interval fallback for tiny or narrow spans and non-finite probes).
  An explicit `dt0 > 0.0` is used as a capped magnitude with no probe.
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

- `sim.rk45(f, t0, y0, t1, options) -> sim.Report<S>` drives the step from `t0` to `t1`. Accepted
  steps reuse the last derivative evaluation as the next first stage (FSAL), so each attempt costs
  six new calls to `f` after the initial evaluation. It stops early with `exhausted = true` and
  `report.stop` set when `max_steps` attempts are used up (`MaxSteps`), the step stalls (`Stalled`),
  or a derivative/state becomes non-finite (`NonFinite`).
- **Backward time**: `sim.rk45(f, 1.0, std.f64.E, 0.0, options)` integrates back to `0.0`, with
  negative `dt_next` in the report and in `rk45_step` results.
- `sim.Options` defaults: `rtol = 1e-6`, `atol = 1e-9`, `dt_max = 0.0` (no cap beyond the
  interval), `dt0 = 0.0` (automatic Hairer heuristic), `max_steps = 100_000`, `pi = true`.
- **Evaluation counts** (`report.nfev`): zero span is `0`; nonzero span is
  `1 + 6 * (steps + rejected)` with explicit `dt0 > 0`, and `2 + 6 * (steps + rejected)` when the
  automatic first step runs its probe (if `f(t0, y0)` is already non-finite the probe is skipped).

## High-order adaptive integration (`rk853`, Dormand-Prince 8(5,3))

For tight tolerances and smooth high-accuracy work, `sim.rk853` and `sim.rk853_step` implement
DOP853 with the same `Options`, `Space.scaled_error`, `Report`, PI controller and forward/backward
support as `rk45`:

```blood
let report = sim.rk853(decay, 0.0, 1.0, 1.0, options) // Report<S> with stop and nfev
let step = sim.rk853_step(decay, 0.0, 1.0, 0.2, options)
let middle = step.dense.eval(0.5) // degree-7 dense output, error O(dt^8)
```

- `rk853_step` calls `f` 16 times: 12 stages plus endpoint derivative plus 3 dense-output stages.
  `rk853` reuses the endpoint derivative (FSAL) and skips the dense-only stages, so each attempt
  costs 12 new calls to `f` (`nfev` follows the same probe/span rules as `rk45` with 12 instead
  of 6). The controller uses exponent `-1/8` with the same safety and clamp.
- `Dense853.eval(theta)` is the degree-7 continuous extension; `theta = 1` matches `Step853.state`
  up to rounding; values outside `[0, 1]` extrapolate.
- Coefficients, error estimators and dense-output matrices are generated from SciPy's `DOP853`
  (`dop853_coefficients.py` and `rk.py`, pinned commit recorded in `dop853.blood`) and verified
  bit-for-bit against them.
- **Observer and requested-time sampling**: `rk853_each(f, t0, y0, t1, options) { t, y => ... }`
  calls the observer at `t0` and after every accepted step (forward or backward, zero span calls
  it once, no-op callbacks allocate nothing). `rk853_times(f, t0, y0, t1, options, times) { t, y
  => ... }` mirrors `rk45_times` (sorted times in `[t0, t1]` in the integration direction, else
  `std.Malformed { at }`) and samples interior times from the degree-7 dense output of the
  accepted step that covers them. Building that interpolant costs three extra calls to `f`, only
  on steps that contain an interior requested time, and those calls are included in `report.nfev`.
  Both report the same `stop` reasons and `nfev` conventions as `rk853`.
- **Events**: `locate_event853` and `rk853_event` provide terminal event location on DOP853
  degree-7 dense output with the same `Direction`, `EventOptions` and `EventReport` shape as the
  DOPRI5 event helpers (details in the Events section below).

## Stiff integration (`ros23`, ROS23)

For stiff problems where explicit steps collapse, `sim.ros23` implements the modified
Rosenbrock triple (order 2, L-stable; Shampine-Reichelt `ode23s` / `Rosenbrock23`) with the same
`Options`, `Report`, `StopReason`, exact `nfev`, automatic first step and PI/I controller as the
explicit drivers:

```blood
fn prothero(t: f64, y: f64) -> f64 {
    -100000.0 * (y - std.f64.cos(t)) - std.f64.sin(t)   // exact solution y = cos t
}

let report = sim.ros23(prothero, 0.0, 1.0, 1.0, options)   // ~645 steps vs ~30,000 for rk45
```

- Direct path `ros23_step` / `ros23` uses `S: Implicit<M>` (`Implicit` built in for `f64`,
  `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`, `math.Vec3`): one forward-difference Jacobian
  factor per attempt, reused by all three stages, with a perturbation scaled to the state
  precision (`sqrt(f64 eps)` or `sqrt(f32 eps)`).
- Matrix-free path `ros23_jf_step` / `ros23_jf` uses `S: InnerProduct + Space + Copy`
  (`InnerProduct` built in for scalars, `math` vectors and `Particle<S>`): every stage is a
  BiCGSTAB solve applying `J` by finite differences. It works for states with no `Implicit`
  impl, for example `Particle<math.DVec2>` or a custom state type.
- `InnerProduct` adds `dot`, precision hints with defaults (`krylov_tolerance()` at `1e-10`,
  overridden to `1e-5` for `f32`/`Vec2`/`Vec3`; `fd_relative()` at `sqrt(f64 eps)`, overridden
  to `sqrt(f32 eps)`; both delegated by `Particle<S>`), the `jvp` hook
  `(f, t, y, f0, dt, v) -> (J v, calls)`, and right-preconditioner hooks `precondition(r)` and
  `apply_preconditioner(f, t, y, f0, dt, a, r) -> (M^-1 r, calls)`. Built-in vector states
  (`DVec2`, `DVec3`, `Vec2`, `Vec3`) use the full shifted-system inverse from
  `Implicit.factor`/`solve` (finite-difference Jacobian columns), with its extra `f` calls
  included in `report.nfev`; scalars use identity and `Particle<S>` delegates `precondition`
  componentwise. Built-in states call the public `sim.finite_difference_jvp` helper; custom
  states can override `jvp` with an analytic Jacobian product and
  `precondition`/`apply_preconditioner` with an approximate inverse without changing the ODE
  solution. `Implicit<M>.factor` returns `(Option<M>, calls)` and `.solve` applies the factor.
  `ROS23_D` and `ROS23_E32` are the method constants.
- `Ros23Step<S>` is `{ state, error, dt_next, dense }`; `error <= 1.0` accepts the attempt.
  `dense` is a cubic Hermite `Ros23Dense<S>` over the attempted step built from the endpoint
  states and derivatives: `dense.eval(theta)` is accurate to `O(dt^4)` for the state, matches the
  endpoints at `theta = 0` and `1`, extrapolates outside `[0, 1]`, and works for forward or
  backward steps. A failed factor (`error = inf`) carries a zero placeholder.
- Requested-time sampling: `ros23_times` (direct) and `ros23_jf_times` (matrix-free) integrate
  like `ros23`/`ros23_jf` and call `on_sample(t, y)` at each requested time from the accepted
  step's `Ros23Dense` interpolant. Times must be sorted in the integration direction and inside
  `[t0, t1]` (duplicates allowed) or the call fails with `std.Malformed { at }`; times equal to
  `t0`/`t1` use the endpoints, interior times cost no extra field calls, and a run stopped early
  leaves later times unsampled. `steps`, `rejected`, `nfev`, `stop` and `state` match the plain
  driver.
- Accepted-step observers: `ros23_each` (direct) and `ros23_jf_each` (matrix-free) call
  `on_step(t, y)` at `t0` and after every accepted step; rejected attempts and failed factors
  are never reported, and an early stop reports only accepted steps before it. A no-op observer
  matches `ros23`/`ros23_jf` in `steps`, `rejected`, `nfev`, `stop` and `state`; a zero-length
  interval calls `on_step(t0, y0)` once with `nfev = 0`.
- Terminal events: `ros23_event` (direct) and `ros23_jf_event` (matrix-free) stop at the first
  qualifying zero of `event(t, y)` using the shared `Direction`, `EventOptions` and
  `EventReport` contract of `rk45_event`/`rk853_event`. `g(t0, y0) == 0` is suppressed, endpoint
  roots use the accepted state, interior crossings are located by `locate_event_ros23` on the
  cubic Hermite `Ros23Dense` interpolant (no extra field calls; event-time accuracy `O(dt^4)`),
  and forward/backward runs use time-based directions. Without a crossing the report matches
  `ros23`/`ros23_jf` in `steps`, `rejected`, `nfev`, `stop` and `state`.
- Matrix-free Rodas4/Rodas5 observability: each of `rodas4_jf`, `rodas4_ap`, `rodas5_jf` and
  `rodas5_ap` has matching `_each`, `_times`, `_segments`, `_event` and `_hybrid` drivers on the
  cubic Hermite `Ros23Dense` output. They preserve the plain driver's `steps`, `rejected`,
  `nfev`, `stop` and `state` when no event fires, sample interior times and locate roots with no
  extra field calls, support backward runs and custom `InnerProduct` /
  `AdaptivePreconditioner<M>` states, and count every Krylov and `prepare` evaluation exactly.
- Adaptive variable-step BDF2: `bdf2` (with `bdf2_each`, `bdf2_times`, `bdf2_segments` and
  `bdf2_event`) provides an L-stable second-order backward differentiation solver on top of
  `S: Implicit<M>`; `bdf2_jf`/`bdf2_ap` provide the same solver for `S: InnerProduct` states
  using BiCGSTAB with `InnerProduct.jvp` and optional `AdaptivePreconditioner<M>` factors,
  together with matching `_each`, `_times`, `_segments` and `_event` drivers. The first
  accepted step is backward Euler; later steps use variable-step BDF2 with simplified Newton
  and one factor per solve. Local error is estimated by Richardson comparison of the full
  step with two half steps (controller exponent `-1/3`, `-1/2` on the startup step), and
  accepted steps carry cubic Hermite `Ros23Dense` output for observers, requested-time
  sampling, segments and terminal events. All paths support forward and backward runs, zero
  spans, exhaustion and exact `nfev` (counting every Krylov and `prepare` evaluation);
  higher-order BDF and Radau IIA variants are future work.
- Forward and backward time, zero span, `dt0`/`dt_max` and FSAL reuse work as in `rk45`.
- Stop reasons: `ReachedEnd`, `MaxSteps`, `Stalled` (a singular or non-finite factor shrinks the
  step until it stalls) and `NonFinite` (non-finite stage/error with a valid factor).
- Limits: `Implicit` covers the six built-in scalar/vector types; custom states and
  `Particle<S>` use the matrix-free path. Matrix-free tolerance and finite-difference steps
  follow `InnerProduct.krylov_tolerance()`/`fd_relative()`, with single-precision overrides;
  custom `InnerProduct.jvp` hooks can supply analytic Jacobian products and
  `InnerProduct.precondition`/`apply_preconditioner` hooks can supply right preconditioners;
  built-in vector states get the full shifted-system inverse as a preconditioner while scalars
  use identity. Higher-order BDF and Radau IIA methods are future work. See
  [docs/STIFF.md](docs/STIFF.md) for method notes, measured tables and references.

## Events (`rk45_event`, `locate_event`, `rk853_event`, `locate_event853`)

Stop at the first zero crossing of an event function `g(t, y)`, located on the dense output
(DOPRI5 or DOP853):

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

- `Direction`: `Any`, `Rising` (negative to positive as time increases), `Falling` (positive to
  negative as time increases). The meaning does not depend on the integration direction: a
  backward run (`t1 < t0`) of the event and hybrid drivers encounters roots in decreasing time
  order but classifies each root with the same time orientation a forward run would use.
- `EventOptions`: `direction = Any`, `tol = 1e-12` (absolute time width of the bisection bracket,
  not a bound on event-time error), `max_iter = 80`, `probe = 1e-4` (root-at-start probe fraction
  in `(0, 1)` used by `rk45_hybrid` only).
- `EventReport<S>`: `{ state, t, g, steps, rejected, dt_next, found, exhausted, stop, nfev }`.
  Without a crossing it matches `rk45` (including `stop` and `nfev`); when an event fires,
  `state` is the dense-output state at the root, `stop = StopReason.Event`, `found = true`, and
  `dt_next` comes from the bracketing attempt.
- `sim.locate_event(dense, event, t, dt, event_options) -> Option<EventHit<S>>` locates the first
  qualifying zero inside one `Dense` step (`EventHit { t, state, g }`). It works for forward and
  backward dense steps with time-based direction; a zero at the step start is excluded and a
  zero at the step end is included.
- `rk45_event` and `rk853_event` support backward runs (`t1 < t0`): the first qualifying
  crossing encountered in integration order is reported, `t0` zeros stay suppressed, and no
  crossing matches `rk45`/`rk853` in reverse.
- **DOP853 events**: `sim.rk853_event(f, event, t0, y0, t1, options, event_options)` mirrors
  `rk45_event` with DOP853 (forward and backward), and
  `sim.locate_event853(dense, event, t, dt, event_options)` works on `Dense853` (forward and
  backward dense steps). Accuracy is limited by the degree-7 `O(dt^8)` interpolant; without a
  crossing the run matches `rk853` (same `nfev`). A zero exactly at an accepted step endpoint
  (in integration order) uses the accepted state with no extra calls; an interior crossing
  builds the interpolant (three extra evaluations of `f`) and includes them in `report.nfev`.
- Limitations: zeros at `t0` are not reported (`g(t0, y0) == 0` is suppressed); crossings are
  detected from endpoint signs, so an even number of roots inside one step can be missed (bound
  step size with `dt_max` for oscillatory `g`); event-time accuracy is limited by the dense
  interpolant (`O(dt^5)` for DOPRI5, `O(dt^8)` for DOP853); rejected attempts do not call
  `event`.

## Hybrid events (`rk45_hybrid`, `rk45_hybrid2`, `rk45_hybrid3`, `rk853_hybrid`, `rk853_hybrid2`, `rk853_hybrid3`)

Continue, stop or reset state at crossings, for bouncing balls, impacts and other hybrid systems:

```blood
let report = sim.rk45_hybrid(cannon, ground, 0.0, math.DVec2.new(0.0, 10.0), 100.0, opts, event_opts) { hit =>
    if hit.g >= 0.0 { sim.EventAction.Continue } else { sim.EventAction.Reset(hit.state) }
}
```

- `EventAction<S>`: `Continue` keeps integrating (the step finishes normally so the same root is
  not re-fired), `Stop` ends the run at the crossing with `stopped = true` and
  `stop = StopReason.Event`, and `Reset(new_state)` replaces the state at the crossing time,
  re-evaluates the derivative for FSAL and continues with the previous suggested step capped by
  the remaining interval.
- Root-at-start guard: when a step starts on a root (at `t0`, after `Continue` on an endpoint root,
  or after `Reset` landing on a root), the driver probes just past the start with the dense
  interpolant to see which side the new state moves to, so repeated impacts (bouncing ball) still
  fire without duplicate detections of the same root. The probe fraction is
  `event_options.probe` (default `1e-4`, must lie in `(0, 1)`); lower it to catch arcs shorter
  than the default probe, at the cost of probing closer to the root's roundoff floor.
- `HybridReport<S>`: `{ state, t, g, steps, rejected, events, last_event, dt_next, stopped,
  exhausted, stop, nfev }`. `events` counts callback invocations (including Stop); `last_event`
  is the zero-based index of the most recent event (`None` before any, `Some(0)` for
  single-event drivers); `nfev` counts calls to `f` (including the extra derivative evaluation
  after a `Reset`). On `Stop`, `g` is the fired hit's value; on a full multi-event run it is
  event A's value at the final state.
- `on_event` is an inline closure or named function receiving `EventHit<S>` by value; it is never
  stored and cannot fail. Same `t0` suppression, endpoint-bracketing and `O(dt^5)` accuracy
  limits as `rk45_event`; at most one crossing is reported per accepted step, and Zeno-like arcs
  shorter than `event_options.probe` (times the step width) stop firing callbacks.
- Backward runs (`t1 < t0`) are supported: roots are encountered in decreasing time with
  time-based `Direction`, `Continue`/`Stop`/`Reset` behave as in forward runs, and a `Reset`
  step magnitude is capped by the signed remaining interval.
- **Multiple event functions**: `sim.rk45_hybrid2` / `sim.rk45_hybrid3` and the DOP853 versions
  `sim.rk853_hybrid2` / `sim.rk853_hybrid3` take two or three named event functions with one
  `Direction` per event and track each event's own root-at-start probe state. `on_event`
  receives `(index, EventHit<S>)` with zero-based index; `report.last_event` records the most
  recent fired index. At most one crossing is delivered per accepted step, the earliest in
  integration order, with the lower index winning ties. `event_options.direction` is ignored
  because each event has its own direction. For more than three events, use the scalar product
  shape: combine `g_a * g_b` with `Direction.Any` and dispatch in the single-event callback from
  the hit state; direction then applies to the product and tangential roots still need a sign
  change. Every stiff path provides the same two/three-event surface on cubic Hermite
  `Ros23Dense` output: `ros23_hybrid2`/`ros23_hybrid3`, `ros23_jf_hybrid2`/`ros23_jf_hybrid3`,
  `ros23_ap_hybrid2`/`ros23_ap_hybrid3`, `rodas4_hybrid2`/`rodas4_hybrid3`,
  `rodas4_jf_hybrid2`/`rodas4_jf_hybrid3`, `rodas4_ap_hybrid2`/`rodas4_ap_hybrid3`,
  `rodas5_hybrid2`/`rodas5_hybrid3`, `rodas5_jf_hybrid2`/`rodas5_jf_hybrid3` and
  `rodas5_ap_hybrid2`/`rodas5_ap_hybrid3`, with independent per-event directions and
  root-at-start probes, earliest-hit selection with lower-index ties, no extra field calls for
  interior crossings, and `+1` in `nfev` per `Reset`.
- **DOP853 hybrid**: `sim.rk853_hybrid(f, event, t0, y0, t1, options, event_options, on_event)`
  provides the same Continue/Stop/Reset callbacks on `Dense853` (forward and backward,
  configurable `probe`, signed `Reset` cap, zero allocation with a no-op path); the `rk853_hybrid2`
  and `rk853_hybrid3` overloads add bounded multi-event dispatch. Without crossings they match
  `rk853`. Because the DOP853 driver skips the dense stages normally, an accepted step that needs
  the degree-7 interpolant (a candidate crossing or a root-at-start probe) builds `dop853_dense`
  once, adds three evaluations of `f` to `nfev`, and shares that interpolant across all events
  on the step; a `Reset` adds one more evaluation for the reinitialised derivative. A run
  starting on a root (for example `g(t0, y0) == 0`) therefore pays one probe's three evaluations
  more than `rk853_event` for the same path.
- A non-finite derivative stops the run with `stop = StopReason.NonFinite`; a reset that cannot
  advance time stalls cleanly with `stop = StopReason.Stalled`.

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
driver allocates nothing and matches `rk45` (including the PI controller, automatic first step,
`stop` and `nfev`). Forward or backward.

## Sampling at requested times (`rk45_times`)

`sim.rk45_times` integrates like `rk45` and calls `on_sample(t, y)` at each time in a sorted
slice, using the dense output of the accepted step that covers it. Steps are not shortened to hit
requested times, and multiple requested times inside one step are all sampled from its
interpolant. Forward or backward.

```blood
let samples: Vec<f64> = []
let report = sim.rk45_times(decay, 0.0, 1.0, 1.0, options, [0.0, 0.25, 0.5, 1.0]) { t, y =>
    samples.push(y)
}?
```

`times` must be non-decreasing for a forward run (non-increasing backward) and lie within
`[t0, t1]`; otherwise the call fails with `std.Malformed { at }` naming the first offending
index. Duplicates are allowed; times equal to `t0` sample `y0` before any step, and times equal to
`t1` sample the final state. Rejected attempts never sample. If the run exhausts early, later
times are left unsampled. The integration matches `rk45_each` with a no-op observer (same
controllers, first step, diagnostics and `nfev`).

## Dense segments (`rk45_segments`, `rk853_segments`)

When you want to keep or plot the trajectory rather than sample it on the fly, `rk45_segments`
and `rk853_segments` hand every accepted step's interpolant to a callback:

```blood
let starts: Vec<f64> = []
let widths: Vec<f64> = []
let segments: Vec<sim.Dense<f64>> = []
let report = sim.rk45_segments(decay, 0.0, 1.0, 1.0, options) { t, dt, dense =>
    starts.push(t)
    widths.push(dt)
    segments.push(dense)
}
```

- `t` is the signed step start and `dt` its signed width (`t + theta * dt` for `theta` in
  `[0, 1]` covers the step; `dt` is negative for backward runs and equals `t1 - t` on the final
  step). `dense` is the quartic `Dense<S>` returned by `rk45_step`, or the degree-7
  `Dense853<S>` returned by `rk853_step` for `rk853_segments`.
- Consecutive segments are contiguous: each segment starts at the previous `t + dt`, and the
  last ends at `t1`. Rejected attempts never call the callback; a zero-span run does not call it.
- `rk45_segments` matches `rk45_each` with a no-op observer (same controllers, first step,
  `stop` reasons and exact `nfev`), and a no-op callback allocates nothing. If the run
  exhausts early, the last emitted segment ends at `report.t`.
- `rk853_segments` mirrors `rk45_segments` on DOP853 (same loop, controllers, `stop` reasons
  and signature shape with `Dense853<S>`), but builds the degree-7 interpolant for every
  accepted segment via `dop853_dense`. Those three extra evaluations of `f` per accepted
  segment are included in `report.nfev`: with explicit `dt0`,
  `report.nfev = 1 + 12 * (steps + rejected) + 3 * steps` (with the automatic first-step probe,
  `2 + 12 * (steps + rejected) + 3 * steps`); rejected attempts never build dense output. A
  no-op callback allocates nothing.
- Both work forward and backward and with any `Space` state; if the run exhausts early, the
  last emitted segment ends at `report.t`.

## N-body gravity (`nbody_*`)

Pairwise Newtonian gravity with optional softening, a symplectic leapfrog step and total energy:

```blood
let bodies: [sim.Body<math.DVec2>; 3] = [
    sim.Body.new(1.0, math.DVec2.new(-1.0, 0.0), math.DVec2.new(0.0, -0.5)),
    sim.Body.new(1.0, math.DVec2.new(1.0, 0.0), math.DVec2.new(0.0, 0.5)),
    sim.Body.new(0.5, math.DVec2.new(0.0, 1.5), math.DVec2.new(0.0, 0.0)),
]
let e0 = sim.nbody_energy(bodies, 1.0, 0.1)
sim.nbody_step(mut bodies, 1.0, 0.1, 0.005)       // kick-drift-kick, 2 force passes, no allocation
let a0 = sim.nbody_accel(bodies, 0u64, 1.0, 0.1)  // acceleration on one body
```

- `Body<S>` is `{ mass, particle }`; `Body.at(mass, pos)` starts at rest, `Body.new(mass, pos,
  vel)` sets velocity. Works with any `Space` state (`f64`, `math.DVec2`, `math.DVec3`, ...).
- `nbody_accel(bodies, i, g, softening)` sums
  `g * m_j * (x_j - x_i) / (|x_j - x_i|^2 + softening^2)^(3/2)` over `j != i`.
- `nbody_step(bodies, g, softening, dt)` performs one velocity-Verlet step in place: half kick,
  drift, half kick. The pairwise kick applies equal and opposite impulses to each pair, so total
  linear momentum is conserved to rounding; the step is time-reversible.
- `nbody_energy(bodies, g, softening)` returns kinetic plus softened potential energy.
- Requires finite non-negative `g` and `softening` (and `i < bodies.len()` for `nbody_accel`);
  zero-distance pairs with zero softening contribute nothing instead of producing NaN.
  Complexity is `O(N^2)` per force pass and every call allocates nothing.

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

- `rk45`, `rk45_each`, `rk45_event`, `rk45_hybrid` and `rk853` require finite `t0`, `t1`,
  `t1 - t0`, `rtol`, `atol`, `dt_max` and `dt0`, with `rtol > 0`, `atol > 0`, `dt_max >= 0`,
  `dt0 >= 0` and `max_steps > 0`; violations trap (`requires_violation`). Finite endpoints whose
  difference overflows (`t1 - t0` infinite) are rejected by that rule instead of burning
  `max_steps` attempts.
- `rk45_step` and `rk853_step` require finite `t`, finite nonzero `dt`, and finite positive
  `rtol`/`atol`. `Particle.hermite` requires `dt != 0`. Event options require finite positive
  `tol` and positive `max_iter`.
- `t1 == t0` returns `y0` with zero steps and does not call `f` (`rk45_each` still calls the
  observer once at `t0`; `rk45_hybrid` evaluates `event(t1, y0)` for `g`).
- If `f` returns NaN or infinity, the driver stops immediately with `stop = StopReason.NonFinite`
  and `exhausted = true` without hanging. If `f` is non-finite from the start, `steps == 0` and
  `t` is unchanged; if `f` turns non-finite mid-run, the run stops at the last accepted state.
- Suggested steps stay finite when finite inputs overflow the controller (`dt_next` is capped at
  `±std.f64.MAX`), and the automatic first step falls back to the whole interval when its estimate
  cannot advance `t0`.
- `velocity_verlet_step`, `symplectic_euler_step` and `yoshida4_step` assume `a(t, x)`;
  velocity-dependent forces belong in `rk4_step` or `rk45`.
- `rk45_times` and `rk853_times` fail with `std.Malformed { at }` when a requested time is out of
  range or out of order for the integration direction. `nbody_accel`/`nbody_step`/`nbody_energy`
  require finite non-negative `g` and `softening`; `nbody_accel` requires `i < bodies.len()`.
- `ros23`, `ros23_jf`, `ros23_step`, `ros23_jf_step`, `ros23_each`, `ros23_jf_each`,
  `ros23_event`, `ros23_jf_event`, `ros23_times` and `ros23_jf_times` require the same
  preconditions as the `rk45` family; `Implicit.factor` returns `(None, calls)` instead of
  trapping on a singular or non-finite factor, so the driver can shrink and retry.
  `ros23_times`/`ros23_jf_times` fail with `std.Malformed { at }` on out-of-range or misordered
  requested times; `ros23_event`/`ros23_jf_event` require finite positive `event_options.tol`
  and positive `max_iter`. The matrix-free Rodas4/Rodas5 `_each`, `_times`, `_segments`, `_event`
  and `_hybrid` drivers use the same preconditions and options as their plain drivers.
- `bdf2`, `bdf2_jf`, `bdf2_ap` and their `_each`, `_times`, `_segments` and `_event` variants
  use the same preconditions as `ros23` (plus finite positive `event_options.tol` and positive
  `max_iter` for events); `_times` drivers fail with `std.Malformed { at }` on invalid requested
  times.
- Not shipped yet: higher-order BDF and Radau IIA methods.

## Comparison with other ecosystems

Researched against SciPy `solve_ivp` (`RK45`, `DOP853`, `Radau`, `BDF`, `LSODA`, events, dense
output, backward), Rust `ode_solvers` (`Rk4`, `Dopri5`, `Dop853`, dense output, PI controller,
output models), Boost.Odeint (fixed/adaptive steppers, observers, integraters, symplectic Euler,
RKN), Julia `DifferentialEquations.jl` (large solver suite, callbacks, dense output, saveat) and
SUNDIALS CVODE/ARKODE (stiff multistep/implicit, rootfinding). Sources and detailed notes are in
[docs/COMPARISON.md](docs/COMPARISON.md); the prioritized next steps are in
[docs/ROADMAP.md](docs/ROADMAP.md) and tracked in the issue ledger
[docs/ISSUES.md](docs/ISSUES.md).

A scheduled agent works through [docs/ISSUES.md](docs/ISSUES.md) one issue per run using the
protocol in [docs/LOOP.md](docs/LOOP.md): sync, gate, write the test first, implement, verify,
push and record.

| Capability | `sim` v0.4.0 | SciPy / Rust `ode_solvers` / odeint / DiffEq |
| --- | --- | --- |
| Fixed-step RK | Euler, midpoint, RK4 | RK4, higher orders |
| Adaptive non-stiff | DOPRI5 (5(4)), DOP853 (8(5,3)) | RK45/DOPRI5, DOP853, Cash-Karp, Tsit5/Vern |
| Per-component tolerances | yes | yes (array `atol`) |
| Controller and first step | PI or I controller, Hairer-style initial step, `dt0` override | PI controllers, initial-step heuristics |
| Dense output | quartic (DOPRI5), degree-7 (DOP853), cubic Hermite (ROS23 steps and particles) | yes (orders 4-7) |
| FSAL reuse | yes (DOPRI5 and DOP853) | yes |
| Events / root finding | terminal events and hybrid continue/stop/reset callbacks on DOPRI5 and DOP853 dense output; terminal events and hybrids on all ROS23 paths and matrix-free Rodas4/Rodas5 paths (plus direct Rodas4/Rodas5); terminal events on all BDF2 paths; up to 3 independent named events on DOPRI5, DOP853 and every ROS23/Rodas4/Rodas5 path | SciPy events, DiffEq callbacks, CVODE rootfinding |
| Output / observer | `rk45_each`, `locate_event` | `t_eval`, observers, `integrate_times`, `saveat` |
| Backward integration | yes (`rk45`, `rk853`, observers/samplers/segments, `rk45_event`/`rk853_event`, `rk45_hybrid`/`rk853_hybrid`) | yes |
| Diagnostics | `stop` reason and exact `nfev` | status/message, stats, retcodes |
| Output / observer | `rk45_each`/`rk853_each` and `_each`/`_times`/`_segments` on all ROS23, Rodas4/Rodas5 and BDF2 paths (direct, matrix-free, adaptive-preconditioned), `ros23_times`/`ros23_jf_times`, `rk45_segments`/`rk853_segments`, `locate_event`/`locate_event853`/`locate_event_ros23` | `t_eval`, observers, `integrate_times`, `saveat`, dense output objects |
| Symplectic particle steppers | symplectic Euler, Verlet, Yoshida-4, Hermite interpolation | odeint symplectic Euler/RKN; DiffEq symplectic |
| N-body gravity helpers | `Body`, `nbody_accel`, `nbody_step`, `nbody_energy` (softened, pairwise) | not in SciPy/Rust `ode_solvers`; DiffEq has `NBodySimulator` |
| Stiff / implicit | ROS23 (order 2), Rodas4 (order 4), Rodas5 (order 5), adaptive variable-step BDF2; direct `Implicit<M>`, matrix-free BiCGSTAB or `AdaptivePreconditioner<M>`, including matrix-free and preconditioned BDF2 | Radau, BDF, Rosenbrock, CVODE |
| Allocation-free steps | yes (verified with `@budget`) | depends on state type |

Next steps, in priority order: higher-order BDF or Radau IIA stiff methods (`docs/STIFF.md`).

## Examples

The `examples/` workspace member contains runnable programs (see [examples/README.md](examples/README.md)):

```sh
blood run examples.orbit.main    # symplectic gravity orbit + energy
blood run examples.bounce.main   # hybrid bouncing ball with Reset/Stop callbacks
blood run examples.lorenz.main   # DOP853 on the Lorenz attractor
blood run examples.nbody.main    # three-body softened gravity with N-body leapfrog
blood run examples.stiff.main    # ROS23 vs DOPRI5 on the stiff Prothero-Robinson problem
```

## Using it

Blood has no central registry: add the package straight from this repository's `v0.43.0` tag:

```sh
blood pkg add github:liulawrence2002/blood-sim@v0.43.0 --name sim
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
blood test --release
blood lint
blood run examples.orbit.main
blood bench -k bench_ --samples 3 --warmup-ms 50 --min-ms 50
```

Tests live in `src/tests/*_tests.blood` (`ode_tests.blood`, `mechanics_tests.blood`,
`adaptive_tests.blood`, `events_tests.blood`, `observe_tests.blood`, `dop853_tests.blood`,
`hybrid_tests.blood`, `times_tests.blood`, `nbody_tests.blood`, `stiff_tests.blood`,
`dop853_drivers_tests.blood`, `dop853_events_tests.blood`, `backward_events_tests.blood`,
`segments_tests.blood`, `dop853_segments_tests.blood`, `hybrid_robustness_tests.blood`,
`dop853_hybrid_tests.blood`, `stiff_segments_tests.blood`, `stiff_hybrid_tests.blood`,
`rodas4_mf_tests.blood`, `rodas5_tests.blood`, `rodas5_surface_tests.blood`,
`rodas5_mf_tests.blood`, `stiff_mf_surface_tests.blood`, `stiff_multi_hybrid_tests.blood`,
`stiff_rodas_multi_hybrid_tests.blood`, `bdf2_tests.blood`, `bdf2_mf_tests.blood`): 260 tests
covering convergence order of every stepper (Euler, midpoint, RK4, DOPRI5, DOP853, ROS23 in
fixed-step and driver form, symplectic Euler, Verlet, Yoshida-4, and Hermite position/velocity),
exact solutions, symplectic energy envelopes, time reversibility including time-dependent
forcing, a circular orbit, velocity-dependent drag, multi-scale per-component tolerances,
dense-output accuracy and extrapolation for DOPRI5 and DOP853, controller and initial-step
behavior, `dt0` / `dt_max` and default first steps, evaluation counts and stop reasons, rejection
and exhaustion, backward integration (including backward event/hybrid runs with time-based
direction, `t0` suppression, Stop/Continue/Reset and backward dense-step location), event
location and direction filtering on DOPRI5 and DOP853 (including dense-stage `nfev` accounting
for DOP853), hybrid continue/stop/reset callbacks on DOPRI5 and DOP853 (bouncing ball,
Continue/Stop mixes, backward Reset, no-crossing parity, dense-stage and reset `nfev`
accounting), configurable
root-at-start probe, two-event product dispatch, and bounded 2/3-event DOPRI5 and DOP853
hybrid drivers with independent directions, shared dense-stage accounting and `last_event`, the
observer (`rk45_each`, `rk853_each`),
requested-time sampling and its validation (`rk45_times`, `rk853_times` including dense-stage
`nfev` accounting), dense segments (`rk45_segments` and `rk853_segments`
forward/backward/contiguity/vector states/exhaustion, DOP853 dense-stage `nfev` accounting),
N-body acceleration/energy/orbit/momentum and allocation behavior, stiff
linear/nonlinear/L-stable/Prothero-Robinson/particle cases plus single-precision direct and
precision-aware matrix-free paths, custom `jvp` and preconditioner hooks, ROS23 cubic Hermite
dense output with exact `nfev` and stop reasons, ROS23 requested-time sampling, accepted-step
observers and terminal events on all ROS23 paths, Rodas4/Rodas5 direct and matrix-free
observability, segments, events, hybrids, two/three-event multi-event hybrids on all stiff
paths, adaptive variable-step BDF2 on direct, matrix-free and adaptive-preconditioned paths
(stiff linear/nonlinear/L-stable/custom-state cases, exact call counts, dense sampling,
segments, events and zero allocation) and custom-state coverage
(forward/backward, duplicates, validation, exhaustion, particle/custom states,
rejected-attempt suppression, endpoint/t0 roots),
overflow/subnormal span handling, non-finite derivatives, zero-allocation budgets, and Hermite
interpolation. `blood bench` discovers the `sim.bench_*` benchmarks in `src/bench.blood`;
[docs/BENCHMARKS.md](docs/BENCHMARKS.md) records a reference baseline, the machine used and the
optional `--compare` workflow.

See [CONTRIBUTING.md](CONTRIBUTING.md) for the development setup, module boundaries and review
gate. Version history is in [CHANGELOG.md](CHANGELOG.md).

## License

MIT
