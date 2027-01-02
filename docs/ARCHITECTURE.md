# Architecture

`sim` is a pure-Blood, capability-free library (`caps: []`) that integrates ODEs and particle
systems over any state type implementing `Space`. This note describes the module boundaries,
shared internal helpers and the invariants the tests enforce.

## Repository layout

```text
package.blood          the sim library package (name "sim", src "src")
workspace.blood        workspace members: "." (sim) and "examples"
src/                   library modules, all in namespace sim
  space.blood            Space trait and built-in vector-space impls
  ode.blood              fixed-step Euler, midpoint, RK4
  adaptive.blood         DOPRI5 stepper/driver, Options, Report, StopReason, first-step helper
  dop853.blood           DOP853 stepper, driver, rk853_each observer, rk853_times sampler, degree-7 dense output
  stiff.blood            InnerProduct, Implicit<M>, AdaptivePreconditioner<M>, ROS23/Rodas4/Rodas5 stiff stepper/drivers (direct + matrix-free + adaptive-preconditioned), adaptive variable-step BDF2 (direct/matrix-free/adaptive-preconditioned), cubic Hermite dense output, observers, requested-time sampling, matrix-free Rodas observability
  events.blood           terminal event location and rk45_event, locate_event853 / rk853_event, locate_event_ros23, ROS23/Rodas4/Rodas5 event drivers and BDF2 event drivers
  hybrid.blood           EventAction / HybridReport / rk45_hybrid, rk45_hybrid2, rk45_hybrid3, stiff ROS23/Rodas4/Rodas5 callbacks (including matrix-free paths) and multi-event stiff hybrids
  dop853_hybrid.blood    rk853_hybrid, rk853_hybrid2, rk853_hybrid3 callbacks on Dense853
  observe.blood          rk45_each accepted-step observer
  times.blood            rk45_times requested-time dense sampling
  segments.blood         rk45_segments / rk853_segments / stiff and direct/matrix-free BDF2 segments per-step Dense<S>, Dense853<S>, Ros23Dense<S> callbacks for buffering/plotting
  mechanics.blood        Particle, symplectic Euler, Verlet, Yoshida-4, Yoshida-6, Hermite interpolation
  nbody.blood            Body, pairwise gravity, N-body leapfrog, energy
  bench.blood            bench_* entry points for blood bench
  tests/                 hermetic tests in namespace sim.tests
examples/              runnable programs (own workspace member, depends on sim via .Path; includes stiff.blood)
docs/                  this file, COMPARISON.md, ROADMAP.md, STIFF.md, BENCHMARKS.md, benchmarks/, LOOP.md, ISSUES.md
.github/workflows/     CI
```

Internal subfolders keep the parent namespace (`sim`), so moving a file between `src/` folders
does not change public paths. Tests live under `src/tests/` because the package sets
`src: "src"`.

## Type surface

| Type | Role |
| --- | --- |
| `Space` | State vector: `zero`, `add`, `sub`, `scale`, `norm`, `scaled_error`. Implemented for `f64`, `f32`, `math.DVec2/DVec3/Vec2/Vec3`; `Particle<S>` forwards to `S`. |
| `Options` | Shared solver choices: `rtol`, `atol`, `dt_max`, `dt0`, `max_steps`, `pi`. Defaults documented in README. |
| `Dense<S>` / `Dense853<S>` | Quartic (DOPRI5) and degree-7 (DOP853) continuous interpolants with `eval(theta)`. |
| `Step<S>` / `Step853<S>` | One attempt: candidate `state`, scaled `error`, signed `dt_next`, `dense`. `accepted()` is `error <= 1.0`. |
| `Report<S>` | Driver result: `state`, `t`, `steps`, `rejected`, signed `dt_next`, `exhausted`, `stop`, `nfev`. |
| `StopReason` | `ReachedEnd`, `Event`, `MaxSteps`, `Stalled`, `NonFinite`. `exhausted` is true for the last three. |
| `EventHit<S>` / `EventReport<S>` | Located crossing `{t, state, g}` and terminal event run result (adds `found`, `stop`, `nfev`). |
| `EventAction<S>` / `HybridReport<S>` | Callback decision (`Continue`, `Stop`, `Reset(S)`) and hybrid run result (adds `events`, `last_event`, `stopped`). |
| `Particle<S>` | `{pos, vel}` that is itself a `Space`; adds `derivative`, `hermite`, `kinetic_energy`. |
| `Body<S>` | `{mass, particle}` for `nbody_accel`, `nbody_step`, `nbody_energy`. |
| `InnerProduct` / `Implicit<M>` / `AdaptivePreconditioner<M>` | Stiff-solver traits: `dot(a, b)`, precision hints `krylov_tolerance()`/`fd_relative()`, the `jvp` Jacobian-vector hook (`finite_difference_jvp` helper) and right `precondition` hook for matrix-free Krylov solves; `factor(f, t, y, f0, a) -> (Option<M>, calls)` and `solve(m, b)` for the direct shifted-system factor; `prepare(f, t, y, f0, a) -> (Option<M>, calls)` and `apply(m, r)` for an adaptive right preconditioner factored once per attempt and reused by all three stage solves. |
| `Ros23Step<S>` / `Ros23Dense<S>` | Stiff attempt: `{ state, error, dt_next, dense }`; `error <= 1.0` accepts; `dense` is a cubic Hermite interpolant (`eval(theta)`, `O(dt^4)`) over the attempted step. |

## Shared internal helpers

These live at file scope in `adaptive.blood` (private, namespace `sim`) and are reused by other
modules. Changing a signature means updating every caller.

| Helper | Contract |
| --- | --- |
| `finite(x)` | Finite-float predicate usable inside `requires` clauses (`std.f64.is_finite` is not). |
| `step_factor(error, err_prev, options)` | PI/I step-size factor: safety `0.9`, clamp `[0.2, 5.0]`, exponent `-0.2`, PI damping `(err_prev/error)^0.04` when `options.pi`. |
| `first_step(f, t0, y0, t1, k0, options) -> FirstStep` | Hairer-style automatic first step; returns signed `dt` and `probes` (0 or 1 extra `f` call). Explicit `dt0 > 0` skips probing. Falls back to a whole-interval step when the estimate cannot advance `t0`. |
| `cap_step(next, options, sgn)` | Caps a signed step suggestion by `dt_max` while preserving direction. |
| `rk45_attempt(f, t, y, dt, k1, options, err_prev) -> Step<S>` | One DOPRI5 attempt with FSAL; owns the finite `dt_next` cap; always calls `f` 6 times after `k1`. |
| `crossed(g0, g1, direction)` | Event sign-change test for `Any`, `Rising`, `Falling` in time order. |
| `crossed_step(g_start, g_end, direction, forward)` | Integration-step crossing test: start excluded, end included, direction interpreted in increasing time. |
| `locate_event(dense, event, t, dt, event_options)` | Bisection on `theta` over one dense step (forward or backward); terminal event helper. |
| `EventOptions.probe` | Configurable root-at-start probe fraction in `(0, 1)` (default `1e-4`) used by the single- and multi-event hybrid drivers (including `ros23_*_hybrid2`/`3`). |

`dop853.blood` has its own core (`dop853_core`, `dop853_dense`) but reuses `finite`, `first_step`,
`cap_step`, `Options`, `Report`, `StopReason` and `Space.scaled_error`. `stiff.blood` reuses the
same helpers plus `SAFETY`, `MIN_FACTOR`, `MAX_FACTOR` and `PI_BETA` for its `-1/3` PI/I
controller.

## Driver invariants

- **Preconditions**: every driver requires finite `t0`, `t1`, `t1 - t0`, `rtol`, `atol`, `dt_max`,
  `dt0`; positive tolerances; non-negative `dt_max`/`dt0`; positive `max_steps`; event options
  require finite positive `tol` and positive `max_iter`. Violations trap `requires_violation`.
- **Zero span**: returns `y0` at `t1` with `steps = 0`, `nfev = 0`, `stop = ReachedEnd` and no
  `f` call. `rk45_each` still calls its observer once; `rk45_hybrid` evaluates `event` for `g`.
- **FSAL and evaluation counts**: `rk45_step` calls `f` 7 times. In drivers, accepted attempts
  reuse the last derivative as the next first stage, so each attempt costs 6 new `f` calls for
  DOPRI5 (12 for DOP853, whose driver skips the three dense-only stages). With a probe from the
  automatic first step: `nfev = 2 + 6 * (steps + rejected)` for DOPRI5 and
  `2 + 12 * (steps + rejected)` for DOP853; with explicit `dt0` the leading 2 becomes 1.
  A non-finite initial derivative skips probing. `rk45_hybrid` adds one call per `Reset`.
  `rk853_segments` builds `Dense853` for every accepted segment, adding 3 calls per accepted
  step (`nfev = 1 + 12 * (steps + rejected) + 3 * steps` with explicit `dt0`, or `2 + ...` with
  the automatic probe); rejected attempts never build dense output.
- **Error scaling**: `Space.scaled_error` weights each component by
  `atol + rtol * max(|y|, |y_next|)`; vectors use RMS, `Particle` uses max of the position and
  velocity measures. Use this instead of inventing another norm.
- **Finite steps**: `rk45_attempt` and `dop853_core` cap `dt_next` at `±std.f64.MAX` when
  `dt * factor` overflows. A finite `t0`/`t1` whose span overflows is rejected by `requires`.
- **Non-finite derivatives**: drivers stop immediately with `stop = NonFinite`, `exhausted = true`
  and the offending attempt counted as rejected; `t`/`state` stay at the last accepted point.
- **Controller history**: rejected attempts reset `err_prev` to zero and retry with I-only
  control; accepted attempts pass their scaled error forward.
- **Backward time**: `rk45`, `rk45_each`, `rk45_segments`, `rk853`, `rk853_each`, `rk853_times`,
  `rk853_segments` and the step functions accept negative `dt`; `dt_next` is signed and steering
  follows the interval direction. `rk45_event`, `rk853_event`, `rk45_hybrid`, `rk853_hybrid` and
  the `locate_event` / `locate_event853` dense-step locators all support backward steps.

## Event and hybrid semantics

- Events are zeros of `event(t, y)`, located on the dense interpolant of the accepted step.
  `g(t0, y0) == 0` is suppressed. Crossings are detected from endpoint signs, so even numbers of
  roots inside one step can be missed; bound the step with `dt_max` for oscillatory events.
- `Direction` is defined with respect to increasing time regardless of integration direction
  (`Rising`: negative to positive as time increases; `Falling`: positive to negative). For a
  backward step the step start is the later time and the step end is the earlier time.
  `crossed_step(g_start, g_end, direction, forward)` excludes the step start and includes the
  step end in integration order; `locate_event` and `locate_event853` bisect on `theta` (start to
  end) using the same predicate. `rk45_event` and `rk45_hybrid` run with signed `h`, `sgn`, and
  `left = (t1 - t) * sgn`; a `Reset` caps its signed step magnitude by `|t1 - t_event|`.
- `EventOptions.tol` is the bracket width in time, not a bound on event-time error. Event-time
  accuracy is limited by the dense interpolant's error (`O(dt^5)` for DOPRI5, degree-7 for
  DOP853); rejected attempts never call `event`.
- `rk45_hybrid` calls `on_event` for the first qualifying root in the accepted step. `Continue`
  finishes the step and uses the endpoint `g` for the next step's start, so the same root is not
  re-tested. `Stop` returns the dense event state with `stop = Event`. `Reset(new_state)` sets the
  state at the event time, recomputes `k1 = f(t_event, new_state)` for FSAL and caps the next step
  by the remaining interval. If the start of a step is a root, the driver probes at `theta =
  event_options.probe` (default `1e-4`, required to be finite in `(0, 1)`) to decide the crossing
  side; arcs shorter than that probe fraction stop producing hits, and lowering `probe` catches
  shorter arcs. `rk45_hybrid` validates `probe` in its `requires`; terminal event drivers ignore
  it.
- `rk45_hybrid2`/`rk45_hybrid3` and `rk853_hybrid2`/`rk853_hybrid3` evaluate two or three named
  event functions per accepted step (per-event `Direction`, per-event `g_prev`, independent probe
  when that event starts on a root). `hybrid_candidate`/`hybrid_candidate853` compute candidate
  hits; `hybrid_pick2`/`hybrid_pick3` select the earliest qualifying hit in integration order
  with ties to the lower index. `on_event` receives `(index, EventHit)`, and
  `HybridReport.last_event` records the most recent fired index. `event_options.direction` is
  ignored by the multi-event drivers. For more than three events, the documented product shape
  remains: `g = g_a * g_b` with `Direction.Any` and callback dispatch from the hit; direction
  applies to the product and tangential roots still need a sign change.
- Callbacks are inline closures or named functions; stored closures cannot capture in Blood and
  callbacks cannot fail or be stored by the driver.
- **DOP853 events** (`locate_event853`, `rk853_event`): same `Direction`/`EventOptions`/
  `EventHit`/`EventReport` contract on `Dense853`, root found by bisection on `theta` with the
  degree-7 interpolant. `rk853_event` mirrors `rk853` (`dop853_core`, 12 calls per attempt, PI/I,
  Hairer first step, `StopReason`) and supports forward and backward runs with the same
  time-based `Direction`/`t0`-suppression contract as `rk45_event`. Without a crossing `nfev`
  equals `rk853`. When an accepted step brackets a crossing: a zero exactly at the step endpoint
  in integration order uses the accepted state (no extra calls, `nfev = 2 + 12*(steps+rejected)`
  on automatic first step); an interior crossing builds `dop853_dense` (3 extra evaluations) and
  includes them in `nfev` (`+3`). `locate_event853` accepts forward and backward dense steps
  with the same rule as `locate_event`.
- **DOP853 hybrid** (`dop853_hybrid.blood`): `rk853_hybrid` (single event) and
  `rk853_hybrid2`/`rk853_hybrid3` (bounded multi-event) reuse `EventAction`/`HybridReport` and
  the same `Direction`/`EventOptions`/root-at-start-probe/backward/`Reset` contracts as the
  DOPRI5 drivers on `Dense853`. They mirror the `rk853` loop (`dop853_core`, 12 calls per
  attempt, PI/I, Hairer first step, signed steps) and match `rk853` when no crossing occurs.
  They build `dop853_dense` lazily: three extra evaluations are added to `nfev` once on each
  accepted step that needs the interpolant (any candidate crossing or root-at-start probe,
  shared across all events on the step), never on rejected attempts. A `Reset` recomputes
  `k1 = f(t_event, new_state)` (+1 in `nfev`) and reinitialises the PI error history;
  `Stop`/`Continue` reuse the step's interpolant. A run starting on a root therefore spends one
  probe's three extra evaluations relative to `rk853_event` on the same path.

- **Stiff hybrid** (`hybrid.blood`): `ros23_hybrid`, `ros23_jf_hybrid`, `ros23_ap_hybrid` and
  `rodas4_hybrid` (plus the Rodas4/Rodas5 matrix-free and direct variants) reuse
  `ros23_hybrid_candidate` on `Ros23Dense` (cubic Hermite bisection and `EventOptions.probe`
  root-at-start probing) with the same `EventAction`/`HybridReport` and backward/`Reset`
  contracts as the explicit drivers. Every stiff path adds bounded two/three-event dispatch
  (`ros23_*_hybrid2`/`3`, `rodas4_*_hybrid2`/`3`, `rodas5_*_hybrid2`/`3`) using
  `hybrid_pick2`/`hybrid_pick3` with independent per-event directions and probes, earliest-hit
  selection and lower-index ties, keeping `last_event` and exact `nfev`.
  Interior crossings cost no extra field calls; `Reset` re-evaluates `f` once at the reset state
  (+1 in `nfev`) and caps the signed step by the remaining interval; no-crossing runs match
  their plain stiff drivers exactly.

## Requested-time sampling (`rk45_times`)

`rk45_times` runs the same integration loop as `rk45_each` with an internal sampling index
instead of an every-step callback. It validates `times` up front: each value must lie in
`[t0, t1]` and be non-decreasing (forward) or non-increasing (backward); otherwise it fails with
`std.Malformed { at: index }`. Times equal to `t0` are sampled from `y0` before any step; each
accepted step then samples every remaining requested time at or before its end (`t_end = t1` on
the last step) using `Dense.eval((s - t) / h)` (or `state` when `theta == 1`). Rejected attempts
and non-finite stops sample nothing; an exhausted run leaves later times unsampled. The driver's
`steps`, `rejected`, `nfev` and `stop` match `rk45_each` with a no-op observer.

`rk853_each` is the DOP853 equivalent of `rk45_each`: same loop as `rk853` (PI/I controller with
exponent `-1/8`, automatic first step, exact `nfev = 1 + probes + 12*(steps+rejected)`, stop
reasons) with `on_step` called at `t0` and after each accepted step; zero span calls the observer
once and does not call `f`.

`rk853_times` mirrors `rk45_times` with one difference: the DOP853 driver normally skips the
three dense-only stages, so when an accepted step covers an interior requested time it calls
`dop853_dense` (three extra field evaluations) and adds 3 to `nfev`; endpoint-only times use the
accepted state without extra calls. The dense interpolant is degree 7 (`O(dt^8)`). Validation,
duplicates, zero span, exhaustion and backward direction follow `rk45_times`.

## Dense segments (`segments.blood`)

`rk45_segments(f, t0, y0, t1, options, on_segment)` runs the same loop as `rk45_each` and
calls `on_segment(t, h, attempt.dense)` after every accepted step, before advancing. `t` is the
signed step start and `h` the signed step width actually used (remaining interval on the last
step, negative for backward runs). The callback receives the existing quartic `Dense<S>` by
value; the driver keeps no ownership of segments and does not allocate. Rejected attempts and
zero-span runs emit no segments; the emitted sequence is contiguous (`segment_{i+1}.t ==
segment_i.t + segment_i.h`) and ends at `t1`, or at the point of an early stop when
`report.exhausted`. `steps`, `rejected`, `nfev`, `stop` and `state` match `rk45_each`.

`rk853_segments(f, t0, y0, t1, options, on_segment)` is the DOP853 counterpart on
`Dense853<S>`. It runs the same loop as `rk853_each` (same controllers, automatic first step,
`steps`, `rejected`, `state` and `stop` reasons) and builds the degree-7 interpolant with
`dop853_dense` for every accepted segment, so each accepted step adds three evaluations of `f`
to `nfev`: `1 + 12 * (steps + rejected) + 3 * steps` with explicit `dt0` (or `2 + ...` with
the automatic first-step probe), compared with `rk853`/`rk853_each` paying 12 per attempt and
no dense stages. Rejected attempts never build dense output; zero-span runs emit no segments
and call nothing. Segments are signed and contiguous and end at `t1`, or at `report.t` on an
early stop; a no-op callback allocates nothing.

`ros23_segments`, `ros23_jf_segments`, `ros23_ap_segments`, `rodas4_segments`,
`rodas4_jf_segments`, `rodas4_ap_segments`, `rodas5_segments`, `rodas5_jf_segments` and
`rodas5_ap_segments` mirror their plain stiff drivers and emit `(t, h, Ros23Dense<S>)` per
accepted step. Their cubic Hermite interpolant uses the endpoint states and derivatives already
computed by the step core, so there are no extra field evaluations and `nfev` matches the plain
driver exactly. Segments are signed, contiguous and end at `t1` (or `report.t` on early stop);
rejected attempts and zero spans emit no callback, and a no-op callback allocates nothing.

## N-body helpers (`nbody.blood`)

`Body<S>` holds a mass and a `Particle<S>`. The pairwise kick iterates pairs `i < j`, computes
the softened inverse-cube factor once and applies equal and opposite impulses to both bodies, so
total linear momentum is conserved to rounding and no acceleration buffer is allocated. The
kick-drift-kick step is velocity Verlet: half kick, drift, half kick (two force passes per
step), second order and time-reversible for `softening >= 0`. `nbody_accel` uses the same pair
formula for a single body; `nbody_energy` sums kinetic energy plus the softened potential
`-g m_i m_j / sqrt(r^2 + softening^2)`. Zero-separation pairs with zero softening are skipped so
they never produce NaN. All helpers are `O(N^2)` and allocation-free; `g` and `softening` require
finite non-negative values, and `nbody_accel` requires `i < bodies.len()`.

## Stiff solver (`stiff.blood`)

`InnerProduct` adds `dot`, `krylov_tolerance()`/`fd_relative()`, `jvp`, `precondition` and
`apply_preconditioner` to `Space` for matrix-free Krylov operations; `Implicit<M>` factors and
solves the shifted system `W = I - a J` (one factor reused by all three ROS23 stages; built-in
for `f64`, `f32`, `DVec2`, `DVec3`, `Vec2`, `Vec3`, with FD Jacobian columns using `sqrt(f64 eps)`
or `sqrt(f32 eps)` per precision). `ros23`/`ros23_step` use the direct factor;
`ros23_jf`/`ros23_jf_step` use right-preconditioned BiCGSTAB with the trait's `jvp` hook for
any `InnerProduct` state (built-ins call `finite_difference_jvp`; built-in vectors use the full
shifted-system inverse as `apply_preconditioner` via `Implicit.factor`/`solve`, scalars use
identity, and custom states can supply analytic products and approximate inverses), taking the
inner residual
tolerance and FD relative step from the trait (`1e-10`/`sqrt(f64 eps)` defaults, single-precision
overrides for `f32`/`Vec2`/`Vec3`, delegated by `Particle<S>`). Both advance with the L-stable second-order formula and estimate error by
`(dt/6)(k1 - 2k2 + k3)` through `Space.scaled_error`. `Options.pi` selects the PI or I-only
controller with exponent `-1/3`. The cores return the exact number of field evaluations so
`Report.nfev` matches the calls (direct scalar attempt: time derivative + factor column + two
field evaluations = 4 calls for `f64`/`f32`; `DVec2`/`Vec2` 5, `DVec3`/`Vec3` 6; matrix-free
counts each BiCGSTAB JVP). `ros23_ap`/`ros23_ap_step` use the same matrix-free tableau but call
`AdaptivePreconditioner.prepare` once per attempt and share that factor across all three BiCGSTAB
solves via `apply` (built-ins delegate to `Implicit<M>`; `.None` falls back to identity), counting
`prepare` calls and JVPs in `nfev`. `ros23_ap_each`, `ros23_ap_times` and `ros23_ap_event` mirror
the `ros23_jf_*` observer, sampling and event contracts on the same core. `rodas4`/`rodas4_step`
use the same `Implicit<M>` factor once per attempt for six Rodas4 stages (`RODAS4_GAMMA = 0.25`),
the `k6` embedded error estimate with exponent `-1/4`, `ros23_finish_with` for shared step
control and `Ros23Dense` for cubic Hermite dense output, with `f_end` FSAL-reused.
`rodas4_jf`/`rodas4_ap` share the same stage coefficients through `rodas4_stage_jf` /
`rodas4_stage_ap` (BiCGSTAB and pre-factored `AdaptivePreconditioner<M>`), counting every
Krylov field evaluation and `prepare` call in `nfev`. `rodas5`/`rodas5_step` use the same
`rodas4_stage` solve helper and `ros23_finish_with` controller with eight stages,
`RODAS5_GAMMA = 0.19` and `-1/5` exponent for the `k8` error estimate; `rodas5_jf`/`rodas5_ap`
share the eight-stage coefficients through `rodas5_stage_jf`/`rodas5_stage_ap` with BiCGSTAB and
a per-step `AdaptivePreconditioner<M>` factor respectively.
A singular/non-finite factor makes the attempt fail (`ok = false`),
so the driver shrinks `dt` until retry succeeds or the step stalls (`Stalled`); a non-finite
stage/error with a valid factor stops immediately (`NonFinite`). `ros23_times`/`ros23_jf_times`
mirror `ros23`/`ros23_jf` (same loop, controllers, stop reasons and exact `nfev`) and call
`on_sample(t, y)` at requested times from `Ros23Dense`: times must be sorted in the integration
direction inside `[t0, t1]` (else `std.Malformed { at }`), duplicates are allowed, endpoint
times use the endpoints, interior samples cost no extra field evaluations, and an exhausted run
leaves later times unsampled. `ros23_each`/`ros23_jf_each` mirror the same drivers while calling
`on_step(t, y)` at `t0` and after each accepted step; rejected attempts and failed factors are
never reported, early stops report only accepted steps, zero span calls the observer once with
`nfev = 0`, and a no-op observer matches the plain driver's report. `ros23_event`/`ros23_jf_event`
run the same loops and stop at the first qualifying zero of `event(t, y)` with the shared
`Direction`/`EventOptions`/`EventReport` contract: `t0` roots are suppressed, rejected attempts
and failed factors do not call `event`, endpoint roots use the accepted state, interior
crossings are bisected by `locate_event_ros23` on `Ros23Dense` with no extra field calls
(`O(dt^4)` event-time accuracy), backward runs use time-based directions, and no-crossing runs
match `ros23`/`ros23_jf` in `steps`, `rejected`, `nfev`, `stop` and `state`. Every matrix-free
Rodas4/Rodas5 path (`rodas4_jf`, `rodas4_ap`, `rodas5_jf`, `rodas5_ap`) exposes the same `_each`,
`_times`, `_segments`, `_event` and `_hybrid` contracts on its `Ros23Dense` output: parity with
its plain driver when no event fires, backward runs, custom `InnerProduct`/
`AdaptivePreconditioner<M>` states, exact `nfev` including Krylov and `prepare` calls, and no
extra field calls for sampling, root location or segments. `bdf2` provides an adaptive variable-step L-stable second-order BDF solver on
`S: Implicit<M>`; `bdf2_jf` and `bdf2_ap` run the same algorithm on `S: InnerProduct` states
with BiCGSTAB stage solves (and one `AdaptivePreconditioner<M>` factor per solve for `_ap`).
Backward Euler starts the history, variable-step BDF2 uses simplified Newton with one factor
per full/half solve, and Richardson comparison of the full step with two half steps supplies
the local error estimate. Accepted steps feed the same `Ros23Dense` output to the `_each`,
`_times`, `_segments` and `_event` drivers on all three paths, with exact `nfev` over every
full/half-solve and Krylov/preconditioner evaluation. `docs/STIFF.md` records method notes,
measured tables and limits (ROS23/Rodas4/Rodas5/BDF2 dense output, sampling, observers, events,
hybrids and segments exist; higher-order BDF/Radau IIA are future work).

## Benchmarks

`src/bench.blood` exposes `pub fn bench_*(mut b: std.perf.Bencher) -> u64` entry points discovered
by `blood bench`: fixed RK4, DOPRI5 (decay, oscillator), DOP853 Lorenz, Verlet/Yoshida-4/Yoshida-6 orbits, stiff ROS23/Rodas4/Rodas5 and
the three-body N-body step. Each returns an accumulator derived from the result so the solver
work cannot be elided. Use `blood bench --save NAME` / `--compare NAME` to catch regressions;
[docs/BENCHMARKS.md](BENCHMARKS.md) records a committed reference baseline and the optional
compare workflow (not a required CI gate because timings are machine- and load-dependent).

## Testing strategy

- Tests live in `src/tests/*_tests.blood` (namespace `sim.tests`). Shared helpers: `near`
  (`ode_tests.blood`), `exp_field`/`oscillator_field`/`nan_field`/`inf_field`/`zero_field`
  (`adaptive_tests.blood`), `harmonic_accel`/`harmonic_field`/`forced_accel`
  (`mechanics_tests.blood`). Feature helpers are prefixed `dop853_`, `hybrid_`, `nbody_` and
  `stiff_`.
- Assert observable behavior: convergence-order ratios, closed-form solutions, energy envelopes
  over a whole run, event times, `nfev`/`stop`, allocation budgets. Avoid pinning controller
  constants or a single phase.
- Zero-allocation wrappers use `@budget(max_heap_allocs: 0)` and cover fixed, adaptive, dense,
  event, hybrid and observer paths.
- Gates: `blood check`, `blood lint`, `blood test`, `blood test --release`, plus running the
  examples. CI runs the same on Ubuntu 24.04.
