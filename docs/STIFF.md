# Stiff integration: ROS23

`src/stiff.blood` adds a stiff solver family to `sim`: the modified Rosenbrock triple
(order 2, L-stable) from Shampine & Reichelt (1997), also known as MATLAB `ode23s` and
OrdinaryDiffEq `Rosenbrock23`, the fourth-order L-stable `rodas4` method from Hairer &
Wanner, and the fifth-order stiffly accurate `rodas5` method from Di Marzo (1993). All three
share `Options`, `Report`, `StopReason`, exact `nfev`, the automatic Hairer first step and the
PI/I controller with the explicit drivers.

## Public surface

```blood
pub trait InnerProduct {
    fn dot(a: Self, b: Self) -> f64
    fn krylov_tolerance() -> f64 { 1.0e-10 }
    fn fd_relative() -> f64 { 1.4901161193847656e-08 }
    fn jvp(f: (f64, Self) -> Self, t: f64, y: Self, f0: Self, dt: f64, v: Self) -> (Self, u64)
    fn precondition(r: Self) -> Self
    fn apply_preconditioner(f: (f64, Self) -> Self, t: f64, y: Self, f0: Self, dt: f64, a: f64, r: Self) -> (Self, u64) {
        (Self.precondition(r), 0u64)
    }
}
```
Implemented for `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`, `math.Vec3` and
`Particle<S>` where `S: InnerProduct + Space + Copy`. `krylov_tolerance()` is the relative
inner BiCGSTAB residual tolerance (default `1e-10`; overridden to `1e-5` for `f32`, `Vec2`,
`Vec3`) and `fd_relative()` is the matrix-free finite-difference perturbation (default
`sqrt(f64 eps)`; overridden to `sqrt(f32 eps)` for single precision). `Particle<S>` delegates
both hints to `S`; custom single-precision states can override them. `jvp` is the Jacobian-vector
product hook `(J v, calls)` used by matrix-free ROS23; built-in states call the public
`finite_difference_jvp` helper, and custom states can implement an analytic product (returning
the number of field calls made so `nfev` stays exact) or call the helper directly.
`precondition` is the simple right preconditioner `M^-1 r` hook; `apply_preconditioner` is the
system-aware variant with the extra `f` calls it makes. The default `apply_preconditioner` calls
`precondition` with zero extra calls. Built-in vector states (`DVec2`, `DVec3`, `Vec2`, `Vec3`)
override it with the full shifted-system inverse from `Implicit.factor`/`solve` (finite-difference
Jacobian columns; extra `f` calls included in `nfev`); scalar built-ins use identity and
`Particle<S>` delegates `precondition` componentwise.

```blood
pub trait Implicit<M> {
    fn factor(f: (f64, Self) -> Self, t: f64, y: Self, f0: Self, a: f64) -> (Option<M>, u64)
    fn solve(m: M, b: Self) -> Self
}
```
`factor` builds `W = I - a J` by forward differences and returns its inverse factor (or `None`
when singular or non-finite) plus the number of field evaluations it made. Built-in impls:
`f64` (`M = f64`), `f32` (`M = f32`), `math.DVec2` (`M = (DVec2, DVec2)`), `math.DVec3`
(`M = (DVec3, DVec3, DVec3)`), `math.Vec2` (`M = (Vec2, Vec2)`) and `math.Vec3`
(`M = (Vec3, Vec3, Vec3)`). Double-precision states perturb by `sqrt(f64 eps)`; `f32`/`Vec2`/
`Vec3` use `sqrt(f32 eps)` so the finite-difference step is representable in single precision.

```blood
pub trait AdaptivePreconditioner<M> {
    fn prepare(f: (f64, Self) -> Self, t: f64, y: Self, f0: Self, a: f64) -> (Option<M>, u64)
    fn apply(m: M, r: Self) -> Self
}

pub const ROS23_D: f64 = 0.2928932188134524    // 1 / (2 + sqrt(2))
pub const ROS23_E32: f64 = 7.414213562373095  // 6 + sqrt(2)
pub const RODAS4_GAMMA: f64 = 0.25              // Rodas4 diagonal parameter
pub const RODAS5_GAMMA: f64 = 0.19              // Rodas5 diagonal parameter

pub struct Ros23Dense<S> { ... }                 // dense.eval(theta) cubic Hermite
pub struct Ros23Step<S> { pub state: S, pub error: f64, pub dt_next: f64, pub dense: Ros23Dense<S> }

pub fn ros23_step<S: Implicit<M> + Space + Copy, M: Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn ros23<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn ros23_each<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn ros23_event<S: Implicit<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn ros23_times<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>

pub fn ros23_jf_step<S: InnerProduct + Space + Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn ros23_jf<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn ros23_jf_each<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn ros23_jf_event<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn ros23_jf_times<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>

pub fn ros23_ap_step<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn ros23_ap<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn ros23_ap_each<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn ros23_ap_times<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn ros23_ap_event<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn ros23_hybrid<S: Implicit<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_hybrid2<S: Implicit<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_hybrid3<S: Implicit<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_jf_hybrid<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_jf_hybrid2<S: InnerProduct + Space + Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_jf_hybrid3<S: InnerProduct + Space + Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_ap_hybrid<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_ap_hybrid2<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn ros23_ap_hybrid3<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_hybrid<S: Implicit<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_hybrid2<S: Implicit<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_hybrid3<S: Implicit<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>

pub fn rodas4_step<S: Implicit<M> + Space + Copy, M: Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn rodas4<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn rodas4_jf_step<S: InnerProduct + Space + Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn rodas4_jf<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn rodas4_jf_each<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn rodas4_jf_times<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn rodas4_jf_segments<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn rodas4_jf_event<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn rodas4_jf_hybrid<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_jf_hybrid2<S: InnerProduct + Space + Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_jf_hybrid3<S: InnerProduct + Space + Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_ap_step<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn rodas4_ap<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn rodas4_ap_each<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn rodas4_ap_times<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn rodas4_ap_segments<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn rodas4_ap_event<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn rodas4_ap_hybrid<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_ap_hybrid2<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas4_ap_hybrid3<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_step<S: Implicit<M> + Space + Copy, M: Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn rodas5<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn rodas5_each<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn rodas5_times<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn rodas5_segments<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn rodas5_event<S: Implicit<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn rodas5_hybrid<S: Implicit<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_hybrid2<S: Implicit<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_hybrid3<S: Implicit<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_jf_step<S: InnerProduct + Space + Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn rodas5_jf<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn rodas5_jf_each<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn rodas5_jf_times<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn rodas5_jf_segments<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn rodas5_jf_event<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn rodas5_jf_hybrid<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_jf_hybrid2<S: InnerProduct + Space + Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_jf_hybrid3<S: InnerProduct + Space + Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_ap_step<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t, y, dt, options) -> Ros23Step<S>
pub fn rodas5_ap<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn rodas5_ap_each<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn rodas5_ap_times<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn rodas5_ap_segments<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn rodas5_ap_event<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>
pub fn rodas5_ap_hybrid<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_ap_hybrid2<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>
pub fn rodas5_ap_hybrid3<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event_a, direction_a, event_b, direction_b, event_c, direction_c, t0, y0, t1, options, event_options, on_event) -> HybridReport<S>

pub fn bdf2<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn bdf2_each<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn bdf2_times<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn bdf2_segments<S: Implicit<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn bdf2_event<S: Implicit<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>

pub fn bdf2_jf<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn bdf2_jf_each<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn bdf2_jf_times<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn bdf2_jf_segments<S: InnerProduct + Space + Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn bdf2_jf_event<S: InnerProduct + Space + Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>

pub fn bdf2_ap<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options) -> Report<S>
pub fn bdf2_ap_each<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_step) -> Report<S>
pub fn bdf2_ap_times<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, times, on_sample) -> Report<S>
pub fn bdf2_ap_segments<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, t0, y0, t1, options, on_segment) -> Report<S>
pub fn bdf2_ap_event<S: InnerProduct + AdaptivePreconditioner<M> + Space + Copy, M: Copy>(f, event, t0, y0, t1, options, event_options) -> EventReport<S>

pub fn locate_event_ros23<S: Space + Copy>(dense, event, t, dt, event_options) -> Option<EventHit<S>>
```

- **Direct path** (`ros23`, `ros23_step`): one FD Jacobian factor per step is reused by all
  three stages. Supported states are `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2` and
  `math.Vec3`.
- **Matrix-free path** (`ros23_jf`, `ros23_jf_step`): each `W^-1 b` is a BiCGSTAB solve whose
  operator applies `J` by finite-difference Jacobian-vector products. Works for any
  `InnerProduct` state, including `Particle<S>` and custom states without an `Implicit` impl.
- **Matrix-free Rodas4** (`rodas4_jf`, `rodas4_jf_step`, `rodas4_ap`, `rodas4_ap_step`): all four
  Rodas4 paths share the same six-stage coefficients, `k6` embedded error estimate and cubic
  Hermite dense output. `rodas4_jf` solves each stage by BiCGSTAB with `InnerProduct.jvp` and
  zero extra setup; `rodas4_ap` factors `AdaptivePreconditioner<M>` once per attempt and reuses
  it across all six stage solves (built-ins delegate to `Implicit<M>`). Exact `nfev` counts
  every Krylov field evaluation and `prepare` call, with FSAL reuse of `f_end`.
- **Adaptive-preconditioned matrix-free path** (`ros23_ap`, `ros23_ap_step`): `S: InnerProduct`
  supplies the JVP and inner product, while `S: AdaptivePreconditioner<M>` factors a right
  preconditioner once per attempted step at `(t, y, a)` with `a = dt * ROS23_D` and reuses that
  factor for all three BiCGSTAB stage solves. Built-in scalar and vector states delegate
  `prepare`/`apply` to `Implicit<M>` (one FD Jacobian per attempt instead of one per Krylov
  half-iteration); custom larger states choose their own factor type `M` (for example a diagonal
  or block-Jacobi approximation) and report the exact number of `f` calls made by `prepare`.
  A `.None` factor falls back to identity without failing the step.
- Both paths advance with the second-order L-stable formula (no local extrapolation) and use
  `(dt / 6) (k1 - 2 k2 + k3)` as the third-order local error estimate through
  `Space.scaled_error`. `Options.pi` selects PI or I-only control with exponent `-1/3`, the same
  safety `0.9` and clamp `[0.2, 5.0]` as the explicit drivers.
- `ros23_step` and `ros23_jf_step` return a cubic Hermite `dense` interpolant on every attempt
  with a valid factor. It uses endpoint states and derivatives (`f0 = f(t, y)` and
  `f2 = f(t + dt, y_next)`), matches the endpoints at `theta = 0` and `1`, extrapolates outside
  `[0, 1]`, supports backward steps, and has `O(dt^4)` state interpolation error. Failed factors
  return a zero-state placeholder.
- Forward and backward time (`t1 < t0` works), zero span returns `y0` without calling `f`,
  `dt0`/`dt_max` and the automatic first step behave as in `rk45`, and accepted steps reuse the
  endpoint derivative `f2` (FSAL).
- `ros23_times` and `ros23_jf_times` sample requested times from the accepted step's
  `Ros23Dense` interpolant: times must be sorted in the integration direction and inside
  `[t0, t1]` (otherwise `std.Malformed { at }`), duplicates are allowed, endpoint times use the
  endpoints, several interior times in one accepted step cost no extra field calls, and a run
  stopped early leaves later times unsampled. The loop, controllers, stop reasons and exact
  `nfev` match `ros23`/`ros23_jf`.
- `ros23_each` and `ros23_jf_each` call `on_step(t, y)` at `t0` and after every accepted step;
  rejected attempts and failed factors are not reported, and a run stopped early reports only
  the accepted steps before the stop. Zero span calls `on_step(t0, y0)` once with `nfev = 0`;
  a no-op observer matches `ros23`/`ros23_jf` in all report fields.
- `ros23_hybrid`, `ros23_jf_hybrid`, `ros23_ap_hybrid` and `rodas4_hybrid` extend the
  `EventAction`/`HybridReport` Continue/Stop/Reset contract to cubic Hermite `Ros23Dense`
  output: interior crossings and root-at-start probes cost no extra field calls, a `Reset`
  re-evaluates `f` once at the reset state (counted in `nfev`) and caps the signed step by the
  remaining interval, and no-crossing runs match their plain drivers exactly.
- `ros23_segments`, `ros23_jf_segments`, `ros23_ap_segments` and `rodas4_segments` emit
  `(t, h, Ros23Dense<S>)` per accepted step for buffering or plotting, with the same contiguous
  segment contract as `rk45_segments`/`rk853_segments` and no extra field calls.
- `ros23_ap_each`, `ros23_ap_times` and `ros23_ap_event` extend the observer, requested-time
  sampling and terminal-event contracts to the adaptive-preconditioned path, reusing the same
  `Ros23Dense` interpolant, validation and `nfev` accounting as `ros23_jf_each`,
  `ros23_jf_times` and `ros23_jf_event`.
- `ros23_event`, `ros23_jf_event` and `ros23_ap_event` stop at the first qualifying zero of
  `event(t, y)` using the shared `Direction`/`EventOptions`/`EventReport` contract of
  `rk45_event`/`rk853_event`:
  `g(t0, y0) == 0` is suppressed, rejected attempts and failed factors do not test `event`,
  endpoint roots use the accepted state, and interior crossings are located by
  `locate_event_ros23` on `Ros23Dense` (cubic Hermite bisection, `O(dt^4)` event accuracy, no
  extra field calls). Backward runs use time-based directions; without a crossing the report
  matches `ros23`/`ros23_jf` in `steps`, `rejected`, `nfev`, `stop` and `state`.
- **Multi-event ROS23 and Rodas hybrids**: `ros23_hybrid2`/`ros23_hybrid3`, `ros23_jf_hybrid2`/
  `ros23_jf_hybrid3` and `ros23_ap_hybrid2`/`ros23_ap_hybrid3` add two/three named event
  functions per accepted step on cubic Hermite `Ros23Dense` output, with independent
  `Direction` and root-at-start probe state per event, earliest-hit selection in integration
  order with lower-index ties, `(index, EventHit)` callbacks and `last_event` tracking. They
  keep exact `nfev` (interior crossings add no field calls; each `Reset` adds one derivative
  evaluation), support backward runs and `Continue`/`Stop`/`Reset`, and match the plain driver
  in `steps`, `rejected`, `state`, `stop` and `nfev` when no event fires. The same
  two/three-event contract is available on every Rodas4/Rodas5 path through
  `rodas4_hybrid2`/`rodas4_hybrid3`, `rodas4_jf_hybrid2`/`rodas4_jf_hybrid3`,
  `rodas4_ap_hybrid2`/`rodas4_ap_hybrid3`, `rodas5_hybrid2`/`rodas5_hybrid3`,
  `rodas5_jf_hybrid2`/`rodas5_jf_hybrid3` and `rodas5_ap_hybrid2`/`rodas5_ap_hybrid3`.
- **Matrix-free Rodas observability**: every one of the four matrix-free Rodas paths
  (`rodas4_jf`, `rodas4_ap`, `rodas5_jf`, `rodas5_ap`) ships `_each`, `_times`, `_segments`,
  `_event` and `_hybrid` drivers on the same `Ros23Dense` cubic Hermite interpolant. They mirror
  their plain driver's loop, controllers, stop reasons, `steps`, `rejected`, `state` and exact
  `nfev` (counting every Krylov and `prepare` field call) when no event fires, support backward
  runs and custom `InnerProduct`/`AdaptivePreconditioner<M>` states, validate requested times
  with `std.Malformed { at }`, and locate interior roots with no extra field evaluations.

- **Fourth-order L-stable Rodas4** (`rodas4`, `rodas4_step`): six-stage Rosenbrock using the
  Hairer & Wanner / OrdinaryDiffEq.jl `Rodas4Tableau` with `RODAS4_GAMMA = 0.25`. One
  `Implicit<M>` factor of `W = I - dt/4 * J` serves all six stages; each stage increment
  `k_i` solves `(I - a J) k_i = a (f_i + dt d_i df/dt + C_i k / dt)` with `a = dt/4`, and
  `y_next = y + sum b_i k_i`. The embedded third-order error estimate is `k6` (step exponent
  `-1/4`), dense output is cubic Hermite `Ros23Dense` from endpoint states and derivatives,
  and `f_end = f(t + dt, y_next)` is FSAL-reused. On Prothero-Robinson `lambda = -1e5` at
  `rtol = 1e-6`, `rodas4` needs 11 steps against 541 for ROS23. Matrix-free `rodas4_jf` and
  adaptive-preconditioned `rodas4_ap` share the same coefficients and observability surface.

- **Fifth-order L-stable Rodas5** (`rodas5`, `rodas5_step`): eight-stage stiffly accurate
  Rosenbrock from Di Marzo (1993) with `RODAS5_GAMMA = 0.19` and one `Implicit<M>` factor per
  attempt reused by all stages. The embedded error estimate is `k8` (`O(dt^5)`, step exponent
  `-1/5`), dense output is cubic Hermite `Ros23Dense`, and `f_end = f(t + dt, y_next)` is
  FSAL-reused. A successful attempt costs `1` time derivative + `n` Jacobian columns + `8` field
  evaluations (`f2`..`f8` and `f_end`), so `f64` costs `10`, `DVec2`/`Vec2` `11` and
  `DVec3`/`Vec3` `12` calls per attempt. `rodas5_each`, `rodas5_times`, `rodas5_segments`,
  `rodas5_event` and `rodas5_hybrid` complete the direct observability and event surface, while
  `rodas5_jf`/`rodas5_ap` bring the same eight-stage method and full `_each`/`_times`/`_segments`/
  `_event`/`_hybrid` surface to custom `InnerProduct` states with BiCGSTAB or a per-step adaptive
  preconditioner factor.

- **Adaptive variable-step BDF2** (`bdf2`, `bdf2_each`, `bdf2_times`, `bdf2_segments`,
  `bdf2_event`): an L-stable second-order backward differentiation solver on `S: Implicit<M>`.
  The first accepted step is backward Euler; later steps use the variable-step BDF2 formula
  (`alpha0 y_{n+1} + alpha1 y_n + alpha2 y_{n-1} = h f(t_{n+1}, y_{n+1})` with
  `r = h/h_prev`), solved by simplified Newton with one `Implicit<M>` factor per solve.
  Local error is estimated by Richardson comparison of the full step with two half steps
  (`(y_half - y_full)/3` for BDF2, `y_full - y_half` for the Euler startup step), controlled
  through `Space.scaled_error` with exponent `-1/3` (`-1/2` on the startup step). Accepted
  steps provide cubic Hermite `Ros23Dense` output for observers, requested-time sampling,
  segments and terminal events with no extra field calls; `nfev` counts every full/half-solve
  evaluation including Jacobian columns, and all paths support forward/backward runs, zero
  spans, exhaustion and exact call counts. Matrix-free `bdf2_jf` and adaptive-preconditioned
  `bdf2_ap` apply the same algorithm to `S: InnerProduct` states using BiCGSTAB solves of
  `(I - beta J) delta = residual` with `InnerProduct.jvp`; `bdf2_ap` prepares one
  `AdaptivePreconditioner<M>` factor per solve and reuses it across that solve's Newton
  iterations, and both ship matching `_each`, `_times`, `_segments` and `_event` drivers with
  exact `nfev` (counting every Krylov and `prepare` evaluation).

## Diagnostics and stop reasons

- `nfev` counts every call to `f` exactly. For the direct path each successful attempt costs
  `1` time-derivative difference + `n` Jacobian columns + `2` stage values (`n` is 1, 2 or 3,
  so `f64`/`f32` cost `4`, `DVec2`/`Vec2` cost `5`, and `DVec3`/`Vec3` cost `6` calls per
  attempt); the initial evaluation and the optional automatic-first-step probe are counted too.
  Failures inside the factor are counted with the columns they made before returning `None`.
  For `ros23_jf`, each BiCGSTAB Jacobian-vector product and preconditioner factor is counted as it
  happens; for `ros23_ap`, `prepare` calls are counted once per attempt and each BiCGSTAB JVP as
  it happens. For `rodas4` a successful attempt costs `1` time derivative + `n` Jacobian columns
  + `6` field evaluations (five stage derivatives and `f_end`), so `f64` costs `8`, `DVec2`/`Vec2`
  `9`, and `DVec3`/`Vec3` `10` calls per attempt (with `f_end` reused as the next accepted step's
  `f0`).
- `stop` is `ReachedEnd`, `MaxSteps`, `Stalled` or `NonFinite`. A singular or non-finite factor
  rejects the attempt and shrinks the step; if the shrink stalls, the run returns
  `stop = Stalled`. A non-finite stage/error with a valid factor stops immediately with
  `stop = NonFinite`. `exhausted` is true for `MaxSteps`, `Stalled` and `NonFinite`.

## What it is good at and what to expect

- L-stable: for `y' = lambda y` with very negative `lambda`, a large candidate step contracts
  instead of blowing up like DOPRI5. On the Prothero-Robinson problem and very stiff linear
  systems the step count stays roughly independent of stiffness while `rk45` grows with it.
- Order 2 with a conservative embedded error estimate: at tight tolerances and mild stiffness
  DOPRI5 or DOP853 can still need fewer steps. Keep `rk45`/`rk853` for non-stiff work and use
  `ros23` when stiffness dominates.
- The error is controlled component-wise by `Space.scaled_error`; as with any adaptive solver
  the tolerance bounds the local error estimate, not the global error.

## Measured notes

These numbers were measured on the shipped ROS23 code at v0.17.0 on the development machine with
`rtol = 1e-6`, `atol = 1e-9` unless noted. Use them for relative guidance, not as a guarantee:

| Problem | `rk45` steps | `ros23` steps | `ros23_jf` steps |
| --- | --- | --- | --- |
| Prothero-Robinson `lambda = -1000`, `[0, 1]` | 359 | 408 | 408 |
| Prothero-Robinson `lambda = -1e5`, `[0, 1]` | 30,242 | 645 | 645 |
| `y' = -1000 y`, `[0, 10]` | 3,071 | 368 | 368 |
| 2D stiff linear (`eig -1, -1000`), `[0, 10]` | 3,050 | 436 | 436 |
| Stiff damped particle, `[0, 10]` | 323 | no `Implicit` impl | 122 |

On built-in states `ros23_ap` takes the same accepted steps as `ros23_jf` while using fewer field
evaluations, because `AdaptivePreconditioner<M>` factors `I - a J` once per attempt instead of on
every BiCGSTAB half-iteration.

## Limitations and follow-ups

- `Implicit<M>` covers `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2` and `math.Vec3`;
  custom states and `Particle<S>` use the matrix-free path.
- Matrix-free BiCGSTAB uses `InnerProduct.krylov_tolerance()` and `InnerProduct.fd_relative()`;
  built-ins choose double- or single-precision values, and custom states can override both.
  Right preconditioning is available through `InnerProduct.precondition`/`apply_preconditioner`:
  built-in vector states use the full shifted-system inverse preconditioner, scalars use
  identity, and custom states can override either hook. A factor reused across an entire attempt
  is available through `AdaptivePreconditioner<M>` on `ros23_ap`/`ros23_ap_step` for larger or
  custom states.
- Direct-path Jacobians are forward differences unless you implement `Implicit<M>`; matrix-free
  states can override `InnerProduct.jvp` with an analytic product or call the public
  `finite_difference_jvp` helper.
- Requested-time sampling, accepted-step observers, segments, terminal event drivers and
  single/multi-event hybrids are available on all ROS23, Rodas4 and Rodas5 paths (direct,
  matrix-free and adaptive-preconditioned).
- BDF2 is available on direct, matrix-free and adaptive-preconditioned paths; higher-order BDF
  and Radau IIA methods are out of scope for now.

## References

- Shampine & Reichelt, "The MATLAB ODE Suite", SIAM J. Sci. Comput. 18(1), 1997, section 4.1:
  https://hal.science/hal-01333731
- SciPy `Radau`: https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.Radau.html
- SciPy `BDF`: https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.BDF.html
- SUNDIALS CVODE mathematics: https://sundials.readthedocs.io/en/latest/cvode/Mathematics_link.html
- Boost.Odeint steppers: https://www.boost.org/doc/libs/latest/libs/numeric/odeint/doc/html/boost_numeric_odeint/odeint_in_detail/steppers.html
- OrdinaryDiffEq Rosenbrock methods: https://docs.sciml.ai/DiffEqDocs/stable/solvers/ode_solve/
- KPP Rosenbrock methods: https://kpp.readthedocs.io/en/latest/num_methods/rosenbrock-methods.html
- van der Vorst, "Bi-CGSTAB" (1992), accessible overview: https://en.wikipedia.org/wiki/BiCGSTAB
