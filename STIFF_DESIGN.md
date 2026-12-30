# Stiff-solver feasibility: design note (spike)

Baseline: `b204cfb` (`sim` v0.3.0, Blood 0.0.28). Branch: `feat/stiff-spike`.

Files added (no existing file changed):

- `stiff.blood` — companion traits, finite-difference helpers, matrix-free BiCGSTAB, and a
  modified Rosenbrock triple (Shampine–Reichelt / `ode23s` / `Rosenbrock23`) with a direct
  factor path and a matrix-free path.
- `stiff_tests.blood` — 15 tests (helpers prefixed `stiff_`) covering the traits, factor/solve
  identities, second-order convergence, L-stability, stiff scalar / 2D / 3D / nonlinear /
  particle problems, backward time, limits, failure paths, and zero-allocation budgets.
- `STIFF_DESIGN.md` — this note.

**Verdict: PASS (a sound plan and a working prototype), not merge-ready as-is.** The
architecture is validated and the prototype passes `blood check`, `blood test` (debug and
`--release`: 68 passed, 0 failed) and `blood lint` (0 findings), but it is still a spike: it is
not documented in `README.md`, its public names have not been reviewed, three of the six
built-in state types have no `Implicit` impl, and several production items below remain.

---

## 1. How the reference stiff solvers are built

| Solver | Method | Linear algebra per step | Error and step control | What maps to Blood |
| --- | --- | --- | --- | --- |
| SciPy `Radau` | Implicit Runge–Kutta, Radau IIA, order 5 (RADAU5) [R1] | Needs a Jacobian: dense/sparse array, callable `jac(t, y)`, or finite differences (`None`, with optional `jac_sparsity`); Newton on the collocation system (in RADAU5 the transformed real 3n×3n and complex n×n systems are LU-factored) [R1][B1] | Third-order embedded error estimate; cubic collocation dense output [R1] | Needs a matrix type, Newton iteration and history; not reachable in a spike |
| SciPy `BDF` | Variable-order BDF (1 to 5), quasi-constant step, NDF modification [R2] | Jacobian as dense/sparse array or callable, else finite differences with optional sparsity; Newton with one linear solve per iteration [R2] | Error from the Nordsieck history; step and order change [R2] | Needs per-step history (a fixed array of `S` can hold it) and Newton; no matrix type yet |
| SUNDIALS CVODE | Adams–Moulton (1–12, non-stiff) or BDF in fixed-leading-coefficient form (1–5, stiff) [R3] | Default Newton iteration on `M Δy = -F(y)` with `M ≈ I - γJ`, `γ = h β_{n,0}`; direct dense / banded / sparse solvers and Krylov solvers (SPGMR, SPFGMR, SPBCG, SPTFQMR, PCG) with scaled preconditioning; fixed-point / Anderson iteration for non-stiff; user or difference-quotient Jacobians [R3][R4] | Variable order and step; BDF stability-limit detection [R3] | The split "direct for small N, preconditioned Krylov for large N" matches our two paths; preconditioners were not attempted |
| Boost.Odeint | `implicit_euler` (order 1) and `rosenbrock4` (order 4 with error estimate and dense output) [R5] | System function is a pair `(f, Jacobian)`; `state_type` must be `ublas::vector`, Jacobian `ublas::matrix` (the stepper does its own dense uBLAS factorization) [R5] | `rosenbrock4_controller`: weighted RMS error `val = ‖err_i / (eps_abs + eps_rel max(|x_i|, |x_old_i|))‖`, exponent 1/4, safety 0.9, factor clamp [1/6, 5], PI-style second factor [R5] | Confirms that Rosenbrock + a controller is the simplest stiff stepper, and that tying the state type to one linear-algebra library is the usual shortcut we want to avoid |
| DiffEq (OrdinaryDiffEq.jl) | Stiff families: `Rosenbrock23`, `Rodas4/5P` (Rosenbrock); `KenCarp`, `TRBDF2`, `ImplicitEuler`, `Kvaerno` (SDIRK); `RadauIIA3/5/9` (FIRK); `FBDF`, `QNDF` (BDF) [R6] | Linear solves through LinearSolve.jl (dense LU, sparse, iterative); Jacobians by AD or finite differences; W-methods with Jacobian reuse [R6][R7] | Embedded error estimates; controllers; dense output [R6][R7] | Guidance matches this package: `Rosenbrock23` for small systems at crude/medium tolerances; Radau/BDF only for larger or high-accuracy needs [R6] |
| Shampine & Reichelt (MATLAB `ode23s`), KPP ROS-2/3/4 [R8][R9] | Modified Rosenbrock triple, order 2 with an order-3 error estimate; Hairer–Wanner Rosenbrock methods with an explicit `h γ_i f_t` term and L-stability [R8][R9] | One matrix `W = I - h d J` per step, reused for all three stage solves (LU in MATLAB, LAPACK in KPP); `J` by finite differences, `f_t = ∂f/∂t` by finite differences [R8] | `err = (h/6)(k1 - 2k2 + k3)`; FSAL (the endpoint evaluation is the next step's first); conservative error estimate at infinity [R8] | This is the method implemented. One factor, three solves, no Newton, no history, explicit `f_t` term: the smallest stiff solver that actually behaves on stiff problems |

The common shape across all five: a stiff solver is a **method** (Rosenbrock / SDIRK / Radau /
BDF) times a **Jacobian strategy** (user-supplied or finite differences) times a **linear
solver** (direct factorization or Krylov with preconditioning) times **nonlinear iteration**
(none for Rosenbrock, Newton for the others) times **error/step control**. In `sim`, `Space`
supplies the vector space, and nothing else exists yet.

## 2. The architectural gap

`Space` (`space.blood`) has `zero`, `add`, `sub`, `scale`, `norm`, `scaled_error`. That is
enough for explicit RK, but a stiff step needs, at minimum:

1. a way to approximate the Jacobian `J = ∂f/∂y` at `(t, y)`,
2. a shifted linear solve `(I - a J) x = b` (or a Krylov method to approximate it),
3. an inner product for Krylov iterations and projections.

Finite differences cover (1) with `Space` alone: one `f` evaluation per directional
derivative. For (3) one operation is missing: `dot`. For (2) there is a genuine design choice,
because Blood has no `dyn`, no associated types, no generic trait methods, and no allocation in
hot paths.

**Proposed companion traits (implemented in `stiff.blood`):**

```blood
/// Inner product `<a, b>`; must agree with `Space.norm`: dot(a, a) == norm(a)^2.
pub trait InnerProduct {
    fn dot(a: Self, b: Self) -> f64
}

/// Factor and solve the shifted system `(I - a J) x = b`, `J = df/dy` at `(t, y)`.
/// `M` is the factored operator (one factor serves every stage of a step).
pub trait Implicit<M> {
    fn factor(f: (f64, Self) -> Self, t: f64, y: Self, f0: Self, a: f64) -> Option<M>
    fn solve(m: M, b: Self) -> Self
}
```

- `InnerProduct` is implemented for `f64`, `f32`, `math.DVec2`, `math.DVec3`, `math.Vec2`,
  `math.Vec3` and `Particle<S>`.
- `Implicit<M>` is implemented for `f64` (`M = f64`, the scalar inverse), `math.DVec2`
  (`M = (DVec2, DVec2)`, the two columns of `W^{-1}`) and `math.DVec3`
  (`M = (DVec3, DVec3, DVec3)`, the three columns of `W^{-1}`, via cross products and the
  determinant). Each `factor` forms `J` by forward differences with `sqrt(eps)` perturbation
  (`max(|y_i|, |a f0_i|)` scale) and returns `.None` for a singular or non-finite factor.
  No new matrix structs were needed: the factor type is the column tuple.
- Neither trait extends `Space`: existing `Space` implementors are untouched (no breaking
  change), and a state type opts in per capability. Blood traits cannot declare supertraits
  (`trait A: B` is a parse error in 0.0.28), so generic code writes
  `S: Implicit<M> + Space + Copy, M: Copy` and `S: InnerProduct + Space + Copy`.
- Blood does not allow generic trait methods, so `M` is a trait parameter rather than a
  method-level type. Blood also cannot pass a capturing closure to a trait method, so
  `factor` receives the same plain `(f64, Self) -> Self` field the rest of `sim` uses and
  applies finite differences itself.

**Public surface added (`stiff.blood`):**

```blood
pub trait InnerProduct { fn dot(a: Self, b: Self) -> f64 }
pub trait Implicit<M> {
    fn factor(f: (f64, Self) -> Self, t: f64, y: Self, f0: Self, a: f64) -> Option<M>
    fn solve(m: M, b: Self) -> Self
}

pub const ROS23_D: f64 = 0.2928932188134524      // 1 / (2 + sqrt(2))
pub const ROS23_E32: f64 = 7.414213562373095    // 6 + sqrt(2)

@derive(Copy)
pub struct Ros23Step<S> {
    pub state: S
    pub error: f64
    pub dt_next: f64
}

pub fn ros23_step<S: Implicit<M> + Space + Copy, M: Copy>(f: (f64, S) -> S, t: f64, y: S, dt: f64, options: Options) -> Ros23Step<S>
pub fn ros23<S: Implicit<M> + Space + Copy, M: Copy>(f: (f64, S) -> S, t0: f64, move y0: S, t1: f64, options: Options) -> Report<S>
pub fn ros23_jf_step<S: InnerProduct + Space + Copy>(f: (f64, S) -> S, t: f64, y: S, dt: f64, options: Options) -> Ros23Step<S>
pub fn ros23_jf<S: InnerProduct + Space + Copy>(f: (f64, S) -> S, t0: f64, move y0: S, t1: f64, options: Options) -> Report<S>
```

`ros23*` take the direct `Implicit<M>` path; `ros23_jf*` are the Jacobian-free (matrix-free)
variants for any `InnerProduct` state, solving each stage with BiCGSTAB on finite-difference
Jacobian-vector products. Both reuse `sim.Options` and `sim.Report<S>` unchanged. All four
functions trap (`requires_violation`) on the same preconditions as `rk45` / `rk45_step`.

Alternatives considered and not chosen for this spike:

- Adding `dot` (or solve hooks) to `Space`: breaking change for every existing implementor,
  including `Particle<S>` in `mechanics.blood` (which this spike must not edit), and it mixes
  "vector space" with "linear algebra backend".
- A `Linear` operator trait (`apply`, `solve`): needs a separate operator type, i.e. an
  associated type or another trait parameter plus operator algebra; `Implicit<M>` already
  packages "form `J` from `f`, factor, solve" into the two methods a Rosenbrock method needs.
- Generic `GMRES(m)` with a fixed stack basis: needs `[S; m]` storage and a Hessenberg matrix;
  BiCGSTAB reaches the same goal with a fixed set of loop-carried vectors and no basis.

## 3. Prototype method: modified Rosenbrock triple (Shampine & Reichelt, 1997)

From section 4.1 of [R8] (the method behind MATLAB `ode23s` and OrdinaryDiffEq's
`Rosenbrock23` [R7]); `d = 1/(2 + sqrt(2))`, `e32 = 6 + sqrt(2)`:

```text
f0 = f(t, y)                              (FSAL: reused from the previous accepted step)
T  = df/dt at (t, y)                      (forward difference, step sqrt(eps) max(|t|, |dt|))
W  = I - dt d J,   J = df/dy at (t, y)    (forward differences, one factor per attempt)
W k1 = f0 + dt d T
f1 = f(t + dt/2, y + dt k1 / 2)
W k2 = f1 - k1 + W k1                     (k2 = W^{-1}(f1 - k1) + k1)
y_next = y + dt k2                        (order 2, advanced with the L-stable lower formula)
f2 = f(t + dt, y_next)
W k3 = f2 - e32 (k2 - f1) - 2 (k1 - f0) + dt d T
err = (dt / 6) (k1 - 2 k2 + k3)           (third-order local error estimate)
```

- **Error control:** `err.scaled_error(y, y_next, rtol, atol)` (per component, reusing
  `Space`), exponent `-1/3`, factor `clamp(0.9 * error^(-1/3), 0.2, 5.0)` (the same
  `SAFETY`, `MIN_FACTOR`, `MAX_FACTOR` as `rk45`). A non-finite error is normalised to `+inf`.
- **Step control:** the `ros23` / `ros23_jf` drivers mirror `rk45`: same `first_step` (`dt0`,
  else `|t1 - t0|/100`), same `dt_max` cap, same `max_steps` attempt cap, same stall and
  zero-interval handling, forward and backward.
- **Failure:** a singular/non-finite factor (or a failed BiCGSTAB solve) returns error `+inf`
  and `dt_next = dt * 0.2`, so the driver rejects and shrinks; a non-finite field stalls and
  returns `exhausted = true`.
- **Cost per attempt** (after the initial `f0`): `1` time-derivative evaluation, `n` Jacobian
  column evaluations (`n = 1, 2, 3` for `f64`, `DVec2`, `DVec3`), and `2` stage evaluations
  (`f1`, `f2`): `n + 3` field evaluations for `n + 1` solves. The matrix-free path costs one
  time derivative, two stage evaluations and three BiCGSTAB solves (each iteration is one
  finite-difference JVP, i.e. one field evaluation).

## 4. What was tried first, and why it was rejected

These negative results drove the method choice; they are worth keeping in the roadmap.

1. **Two-stage ROS2-type method with the naive embedded order-1 estimate (`err = k2 - k1`).**
   With `W = I - h γ J`, `γ = 1 - 1/sqrt(2)`, `W k1 = h f0`,
   `W k2 = h f(t + h/2, y + k1/2) + h f0 - k1`, `y_next = y + k2`, the estimate
   `k2 - k1` is not stiffly bounded: for `y' = λ y` it equals
   `(1/2 - γ) q²/(1 - γ q)² y` with `q = h λ`, which tends to `(1/2 - γ)/γ² · y = 2.414 y`
   as `q -> -infinity`. Measured in Blood at `rtol = 1e-6, atol = 1e-9`: Prothero–Robinson
   `y' = -50(y - cos t) - sin t` needed **3209 steps** (5 rejected) and `λ = -1000` needed
   **1975 steps**, versus `rk45`'s **48** and **357**.
2. **The published ROS-2 tableau (KPP / Hairer–Wanner [R9]) with its embedded order-1
   estimate** (`γ = 1 + 1/sqrt(2)`, `α2 = 1`, `a21 = 1/γ`, `c21 = -2/γ`, `m1 = 3/(2γ)`,
   `m2 = 1/(2γ)`, `e1 = e2 = 1/(2γ)`, explicit `f_t` terms). Evaluated numerically (not
   ported): the stability function is L-stable (`R(-100) ≈ 0.0082`, `R(-1e6) ≈ 8.3e-7`), but
   the estimate is order `h²` near zero (`-1.17e-4` at `q = -0.01`, where the true local
   error is `1.3e-6`) and tends to `-0.414 y` at infinity, so at `rtol = 1e-6` the controller
   would be forced to `|h λ| ~ 1e-3`: not usable for tight tolerances.
3. **Step doubling on the two-stage method, returning the full-step state:**
   `state = y_half`, `err = (y_half - y_full)/3`, exponent `-1/3`. Stiffly bounded and A/L-stable
   (the returned state is the plain two-half-step map), but the underlying two-stage method has
   **stiff order 1** on non-autonomous forcing: evaluated numerically, its local error on
   Prothero–Robinson at `t0 = 0.3`, `h = 0.01` is `-1.16e-3` for `λ = -1000` (≈ `12 h²`) and
   `-1.95e-3` for `λ = -1e4` (≈ `19 h²`), where the modified triple has `8.9e-6` at
   `λ = -1000`, `h = 0.01` (≈ `0.09 h³`) and `7.4e-6` at `λ = -1e4`. It also costs 6 solves
   per attempt instead of 3. The actual ROS-2 code was superseded by the triple before that
   variant was ported.
4. **Richardson extrapolation `(4 y_half - y_full)/3` of the two-stage method:**
   `max |R_ext(i y)| ≈ 1.075` at `y ≈ 4.96` (evaluated numerically), so the extrapolated state
   is **not A-stable**. The triple also avoids local extrapolation for this reason: Shampine
   and Reichelt advance with the lower-order (L-stable) formula [R8].
5. **Richardson extrapolation of implicit Euler:** `R_ext(i y)` peaks at `≈ 1.84` near
   `y ≈ 1.01` (evaluated numerically): also not A-stable when the extrapolated state is
   returned.

## 5. Measured results

All numbers below were measured in the worktree with Blood 0.0.28 (`blood test --show-output`
on a diagnostic test that was removed before the commit; the committed tests assert the same
bounds). Defaults otherwise: `rtol = 1e-6`, `atol = 1e-9`, `dt0 = 0` (span/100), `dt_max = 0`.
"Error" is the absolute scalar error or the Euclidean state error against the exact solution.

| Problem | Tolerance | `rk45` steps (rejected) | `rk45` error | `ros23` steps (rejected) | `ros23` error | `ros23_jf` steps (rejected) | `ros23_jf` error |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Prothero–Robinson `λ = -1000`, `[0, 1]` | 1e-6 / 1e-9 | 357 (1) | 2.46e-7 | 405 (2) | 2.18e-7 | 405 (2) | 2.18e-7 |
| Prothero–Robinson `λ = -1000`, `[0, 1]` | 1e-8 / 1e-11 | 737 (2) | 1.22e-9 | 2150 (2) | 8.10e-9 | — | — |
| Prothero–Robinson `λ = -1e5`, `[0, 1]` | 1e-6 / 1e-9 | 30 223 (765) | 1.85e-7 | 642 (3) | 4.30e-8 | 642 (3) | 4.27e-8 |
| Prothero–Robinson `λ = -1e5`, `[0, 1]` | 1e-8 / 1e-11 | 30 310 (586) | — | 5830 (4) | 9.09e-11 | — | — |
| Prothero–Robinson `λ = -1e5`, `[0, 10]` | 1e-6 / 1e-9 | 97 539 (2 461) | — | 6394 (8) | 1.43e-7 | — | — |
| `y' = -1000 y`, `[0, 1]` | 1e-6 / 1e-9 | 349 (12) | 1.64e-10 | 366 (4) | 4.25e-17 | — | — |
| `y' = -1000 y`, `[0, 10]` | 1e-6 / 1e-9 | 3069 (83) | 2.46e-10 | 368 (6) | 4.09e-23 | 368 (6) | 4.09e-23 |
| `y' = -1000 y`, `[0, 100]` | 1e-6 / 1e-9 | — | — | 369 (7) | 3.75e-28 | — | — |
| 2D stiff linear `A = [[-500.5, 499.5], [499.5, -500.5]]`, `[0, 10]` | 1e-6 / 1e-9 | 3045 (104) | 1.24e-9 | 435 (7) | 2.21e-8 | 435 (7) | 2.21e-8 |
| same 2D system, `[0, 10]` | 1e-8 / 1e-11 | 3079 (102) | 6.57e-12 | 2007 (8) | 1.05e-9 | — | — |
| 3D stiff linear `H diag(-1000, -10, -1) H`, `[0, 10]` | 1e-6 / 1e-9 | 3037 (107) | 1.96e-10 | 439 (5) | 4.91e-8 | 439 (5) | 4.91e-8 |
| Nonlinear stiff `y' = -1000 y²`, `[0, 1]` (exact `1/1001`) | 1e-6 / 1e-9 | 55 (3) | 1.61e-9 | 324 (4) | 4.46e-8 | 324 (4) | 4.46e-8 |
| Nonlinear stiff 2D `y1' = -1000 y1², y2' = -2000 y1 y2`, `[0, 1]` | 1e-6 / 1e-9 | 62 (3) | 2.13e-9 | 378 (4) | 5.43e-8 | 378 (4) | 5.43e-8 |
| Stiff damped particle `x'' = -x - 100 v`, `Particle<DVec2>`, `[0, 10]` | 1e-6 / 1e-9 | 322 (16) | (ref `x = 0.9049189`) | no `Implicit` impl | — | 122 (5) | `x = 0.9049166` |

How to read the table:

- **Stiffness, not accuracy, sets `rk45`'s step count.** On `y' = -1000 y` it takes 3069
  steps over `[0, 10]`; `ros23` takes 368 steps there and 369 over `[0, 100]` (the count is
  independent of the interval length once the transient is past). On Prothero–Robinson with
  `λ = -1e5`, `rk45` needs 30 223 steps per unit time (47× more than `ros23` at 1e-6; 5.2×
  more at 1e-8 because its step is pinned at the stability limit). On the 2D and 3D stiff
  systems `ros23` needs about 7× fewer steps.
- **Where `ros23` does not win.** At `λ = -1000` with `[0, 1]` and at tight tolerance it is
  comparable to or worse than `rk45` in steps (405 vs 357 at 1e-6; 2150 vs 737 at 1e-8);
  on the two nonlinear decay problems `rk45` is cheaper in steps because the stiffness
  collapses as the solution decays. `ros23` is a low-order (2) method: steps scale like
  `rtol^(-1/3)`. A high-order stiff solver (Rodas4/5, Radau IIA 5) is the answer for tight
  tolerances, not this method.
- **Step counts are not cost.** `ros23` direct costs `n + 3` field evaluations per attempt
  after FSAL (4 / 5 / 6 for `f64` / `DVec2` / `DVec3`), comparable to `rk45`'s 6 per step.
  `ros23_jf` costs one time derivative, two stage evaluations and three BiCGSTAB solves per
  attempt, i.e. roughly 11 field evaluations for a 1D linear field and 30–40 for 3D; it exists
  for generality (`Particle<S>`, `f32`, `Vec2`, `Vec3`), not for speed.
- **Accuracy is local-error controlled.** The tolerance bounds each step's estimated local
  error. On smooth scalar tests the accumulated global error can exceed `rtol`: forward
  `y' = y` over `[0, 1]` at 1e-6 took 39 steps with global error `7.4e-5`; backward from
  `(1, e)` to 0 took 39 steps with state `0.9999722` (error `2.8e-5`). This is normal for a
  second-order method with few steps, but the docs must say so.

Checks beyond the table:

- **Second-order convergence** (fixed-step candidate states from `ros23_step` /
  `ros23_jf_step`, error ignored; ratios for `N = 20, 40, 80`):
  nonlinear `y' = -y²`: 4.16 and 4.08 (direct and matrix-free agree to `1e-9` on the errors);
  non-autonomous `y' = -y + t` (exercises the explicit `T = ∂f/∂t` term): 4.010 and 4.005;
  `DVec2` rotation: 3.9994 and 3.9999; `DVec3` coupled `H diag(-2, -1, -0.5) H`: 4.015 and 4.007.
- **L-stability where DOPRI5 explodes:** `y' = -1000 y` at `dt = 0.02` (`dt λ = -20`):
  the `ros23_step` candidate state is `-0.1549` (damped; `|R(-20)| < 0.16`) with error
  estimate `1.0e6` (rejected), while the `rk45_step` candidate is `85 514.3`. Repeating the
  L-stable candidate 10 times gives `7.94e-9` (methods are L-stable but the ode23s error
  estimate is deliberately conservative at infinity [R8], so `dt λ = -20` is rejected; large
  steps are accepted once the state is below the absolute tolerance floor).
- **Finite-difference Jacobian accuracy:** forward differences give `J` to about
  `sqrt(eps)`; the DVec3 factor/solve identity matches the analytic inverse to `1.9e-8`
  (`a = 0.005`), the DVec2 identity to `< 1e-8`.
- **Failure paths:** NaN field → `exhausted = true`, `steps = 0`, `t` unchanged, state
  unchanged (both drivers); overflowing factor (`1e308 * y`, `dt = 10`) → factor returns
  `.None`, step reports `error = +inf`, state `0`, `dt_next = 2.0`.
- **Single precision / `Vec2`:** `ros23_jf` with `rtol = 1e-3, atol = 1e-5` steps `f32`
  `y' = y` in 7 steps (0 rejected) and `Vec2` rotation in 8 steps (0 rejected). This passes
  at loose tolerances because the residual can round to zero; the inner tolerance
  `LIN_TOL = 1e-10` is a fixed `f64`-tuned constant, so tight-tolerance single-precision use
  is not claimed.
- **Allocation:** `@budget(max_heap_allocs: 0)` on a wrapper calling `ros23`, `ros23_jf`,
  `ros23_step`, `ros23_jf_step`, `InnerProduct.dot`, `Implicit.factor` and `Implicit.solve`
  over `f64`, `DVec2` and `DVec3` passes in debug and release: every attempt and driver
  loop allocates nothing.

Commands (from the worktree, Blood `bin` directory on `PATH`):

```sh
blood check
blood test            # 68 passed, 0 failed (53 existing + 15 stiff)
blood test --release  # 68 passed, 0 failed
blood lint            # 0 lint findings
```

## 6. Ranked recommendation and remaining work

1. **Keep this as the spike result; promote it to a shipped API in the next minor release
   after review (recommended).** Ship `InnerProduct`, `Implicit<M>`, `ros23_step`, `ros23`,
   plus a matrix-free fallback (`ros23_jf_step`, `ros23_jf` only if the maintainer accepts the
   extra names; otherwise expose only the direct path and keep BiCGSTAB private until a
   non-`Implicit` state needs it). The trait design is additive (no `Space` change, no
   breaking change to existing implementors) and the algorithm is a published, simple,
   one-factor, three-solve method.
2. **Do not ship the two-stage ROS2 variants.** They fail on non-autonomous stiff problems
   (stiff order 1, error estimate not stiffly bounded) and lose to `rk45` on the roadmap's
   own Prothero–Robinson example. Keep them only as the recorded negative result above.
3. **Higher-order stiff method later (v0.5+):** a 4th/5th-order Rosenbrock (Rodas4/5) or
   Radau IIA 5 on the same `Implicit<M>` trait for tight tolerances; BDF/SDIRK only if user
   state types beyond 3D become a target.

Remaining work for a production stiff solver:

- **API review and naming:** `ros23*` vs `rosenbrock23*`; whether `Ros23Step` should reuse
  `Step<S>` (adding a `dense: Option<Dense<S>>` would change the existing struct, so a
  separate type is safer); whether `ros23_jf*` ships; docs in `README.md` and `AGENTS.md`
  (forbidden in this spike).
- **Trait impact:** `InnerProduct` / `Implicit<M>` are companion traits, so `Space`
  implementors are unaffected. `Implicit` is implemented for `f64`, `DVec2`, `DVec3` only;
  `f32`, `Vec2`, `Vec3` need their own impls (or a documented "use `ros23_jf`" story) and
  `Particle<S>` has none (it uses `ros23_jf`). `M` must be `Copy` for the stepper; this is a
  bound at the use site, not in the trait declaration (Blood traits cannot declare
  supertraits).
- **Jacobian strategy:** every attempt forms a new FD Jacobian and a new time derivative.
  Production work: reuse the Jacobian across rejected attempts and across steps when
  `dt * d` changes little (ODE23s forms it every step for robustness [R8]; CVODE and
  DiffEq reuse deliberately [R3][R6]), and accept a user-supplied Jacobian. A user Jacobian
  would be a named `fn(t, y, v) -> S` (JVP) or `fn(t, y) -> S` (J·y), because stored
  closures cannot capture and trait methods cannot take capturing closures; the stepper
  would need a second function parameter.
- **Newton iteration:** not needed for this linearly implicit method. It is required for
  SDIRK, Radau IIA and BDF (nonlinear stage equations, convergence test, simplified Newton
  with a reused `W`, `γ` iteration matrix) and is the main reason those were not attempted.
- **Error estimation:** the `(dt/6)(k1 - 2k2 + k3)` estimate is third order and deliberately
  conservative at infinity (`err` stays `O(y_old)` as `dt λ -> -infinity`, so `dt λ = -20`
  is rejected even though the state is L-stable). A PI controller and an initial-step
  heuristic for stiff problems (the current `dt0` default is `span/100`, which the first
  stiff `f`/`J` rejection corrects) are standard follow-ups.
- **Dense output:** none in this spike. Shampine & Reichelt give a second-order continuous
  extension reusing `W` and `k1`, `k2` [R8, eq. in section 4.1]; it would need either a new
  `Dense`-like type or an event/observer surface for stiff steps.
- **Linear solve:** the direct path uses closed-form 1×1, 2×2 and 3×3 inverses stored as
  columns; no pivoting and no conditioning estimate beyond determinant zero/finiteness
  checks. Larger states need either a user `Implicit` impl (dense LU, banded, sparse with
  their own storage) or a preconditioned Krylov path (`InnerProduct` + BiCGSTAB exists, but
  has no preconditioner; the fixed `LIN_TOL = 1e-10` and `LIN_MAX_ITER = 24` are not
  precision-aware).
- **Allocation constraints:** maintained (zero heap allocations verified for all four
  drivers and both traits). Any future Krylov basis or dense LU must avoid `Vec` in hot
  paths, e.g. fixed-size arrays or caller-owned scratch.
- **Diagnostics and edge cases:** no `nfev`/Jacobian/solve counters yet; the singular-factor
  path currently only triggers through a non-finite `f`, `J` or `W` (e.g. `1e308 * y`),
  because a scalar `W` is rarely exactly zero in floating point; overflow of `W` entries is
  covered by the finiteness checks.

## 7. References

- [R1] SciPy, `scipy.integrate.Radau` — https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.Radau.html
- [R2] SciPy, `scipy.integrate.BDF` — https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.BDF.html
- [R3] SUNDIALS, CVODE Mathematics (BDF FLC form, Newton iteration, `M ≈ I - γJ`, linear solver families) — https://sundials.readthedocs.io/en/latest/cvode/Mathematics_link.html
- [R4] SUNDIALS, CVODE Introduction (direct vs Krylov solvers, GMRES/Bi-CGStab/TFQMR, user Jacobians and preconditioners) — https://sundials.readthedocs.io/en/latest/cvode/Introduction_link.html
- [R5] Boost.Odeint, Steppers (implicit steppers require `(f, Jacobian)` and `ublas::vector` / `ublas::matrix`; `implicit_euler`, `rosenbrock4`, `rosenbrock4_controller` formula) — https://www.boost.org/doc/libs/1_85_0/libs/numeric/odeint/doc/html/boost_numeric_odeint/odeint_in_detail/steppers.html
- [R6] SciML, DifferentialEquations.jl ODE solvers (stiff solver families and selection guidance) — https://docs.sciml.ai/DiffEqDocs/stable/solvers/ode_solve/
- [R7] SciML OrdinaryDiffEq.jl, `rosenbrock_perform_step.jl` (Rosenbrock23: the same tableau, a finite-difference time derivative `dT`, `W = J - M/(dt γ)`, `err = dt/6 (k1 - 2k2 + k3)`) — https://github.com/SciML/OrdinaryDiffEq.jl/blob/master/lib/OrdinaryDiffEqRosenbrock/src/rosenbrock_perform_step.jl ; tableau (`d = 1/(2+√2)`, `c32 = 6+√2`) in https://github.com/SciML/OrdinaryDiffEq.jl/blob/master/lib/OrdinaryDiffEqRosenbrock/src/rosenbrock_tableaus.jl
- [R8] L. F. Shampine and M. W. Reichelt, "The MATLAB ODE Suite", SIAM J. Sci. Comput. 18(1), 1997, section 4.1 (the modified Rosenbrock triple and its conservative error estimate) — https://doi.org/10.1137/S1064827594276424 ; PDF: https://people.eecs.berkeley.edu/~wkahan/Math128/ODEsuite.pdf
- [R9] KPP documentation, "Rosenbrock methods" (Hairer & Wanner IV.7 formulation with `f_t` terms; ROS-2/ROS-3/ROS-4 coefficients) — https://kpp.readthedocs.io/en/latest/num_methods/rosenbrock-methods.html
- [B1] E. Hairer and G. Wanner, *Solving Ordinary Differential Equations II: Stiff and Differential-Algebraic Problems*, 2nd ed., Springer, 1996 (IV.7 Rosenbrock methods, IV.8 Radau IIA / RADAU5) — https://doi.org/10.1007/978-3-642-05221-7
- [R10] H. A. van der Vorst, "Bi-CGSTAB: A fast and smoothly converging variant of Bi-CG for the solution of nonsymmetric linear systems", SIAM J. Sci. Stat. Comput. 13(2), 1992 — https://doi.org/10.1137/0913035
- [R11] D. A. Knoll and D. E. Keyes, "Jacobian-free Newton–Krylov methods: a survey of approaches and applications", J. Comput. Phys. 193, 2004 — https://doi.org/10.1016/j.jcp.2003.08.010
