# Comparison with other ODE and simulation libraries

`sim` targets the same core problem as general ODE libraries in other ecosystems: advance
`y' = f(t, y)` or particle states `x'' = a(t, x)` accurately with adaptive or fixed steps, dense
output, root finding and diagnostics. It additionally owns a small symplectic particle layer and
runs under Blood's `Space` trait with no allocation.

## Feature matrix (sim v0.27.0; other libraries checked 2026-12-30)

Compared versions: SciPy 1.18.1 (`solve_ivp`), Rust `ode_solvers` 0.6.3, Boost.Odeint as shipped
in Boost 1.93.0, DifferentialEquations.jl 8.1.2, and SUNDIALS 7.9.0 (CVODE/ARKODE).

| Capability | `sim` | SciPy `solve_ivp` | Rust `ode_solvers` | Boost.Odeint | DifferentialEquations.jl | SUNDIALS CVODE/ARKODE |
| --- | --- | --- | --- | --- | --- | --- |
| Fixed-step explicit | Euler, midpoint, RK4 | - | `Rk4` | many steppers, `integrate_const` / `integrate_n_steps` | adaptive off on applicable methods | ARKStep / ERKStep fixed step |
| Adaptive non-stiff | DOPRI5 5(4), DOP853 8(5,3) | RK23, RK45, DOP853 | `Dopri5`, `Dopri853` | controlled RK (Dopri5, Cash-Karp, ...) | Tsit5, Vern7/9, DOP853 and more | ARKStep / ERKStep explicit |
| Stiff / implicit | ROS23 (modified Rosenbrock order 2, L-stable; direct `Implicit<M>` or matrix-free BiCGSTAB) | Radau IIA 5, BDF 1-5, LSODA | - | Rosenbrock4, implicit Euler | Rodas5P, KenCarp4, ... | CVODE BDF/Adams, ARKODE DIRK/IMEX |
| Per-component tolerances | yes (`Space.scaled_error`) | array-like `rtol`/`atol` | scalar | vector error norms | element-wise | WRMS norms |
| Controller | PI (default) or I, Hairer-style initial step, `dt0` override | I-controller + initial-step heuristic | PI (`beta` default 0.04), auto `h` | controlled RK steppers | adaptive controllers | pluggable `SUNAdaptController` |
| Dense output | quartic DOPRI5, degree-7 DOP853, cubic Hermite ROS23 steps and particles | RK45 quartic, DOP853 order 7, Radau cubic | Dopri5 order 4, Dopri853 order 7 | DOPRI5 dense output | high-order interpolation, `sol(t)` | `CVodeGetDky`, ARKODE interpolation |
| FSAL reuse | DOPRI5 and DOP853 | yes | yes | yes | yes | method dependent |
| Events / root finding | terminal events on DOPRI5, DOP853 and ROS23/Rodas4 dense output (direct, matrix-free and adaptive-preconditioned); hybrid Continue/Stop/Reset on DOPRI5, DOP853 and stiff ROS23/Rodas4, with up to three independent named events on explicit drivers | `events` with terminal/direction | - | observer only | `ContinuousCallback`, `DiscreteCallback`, `VectorContinuousCallback` | `CVodeRootInit` |
| Output / observer | `rk45_each`/`rk853_each`/`ros23_each`/`ros23_jf_each`/`ros23_ap_each`/`rodas5_each`, `rk45_times`/`rk853_times`/`ros23_times`/`ros23_jf_times`/`ros23_ap_times`/`rodas5_times`, `rk45_segments`/`rk853_segments`/`ros23_segments`/`ros23_jf_segments`/`ros23_ap_segments`/`rodas4_segments`/`rodas5_segments`, `locate_event`/`locate_event853`/`locate_event_ros23` | `t_eval`, `dense_output` | `Dense`/`Sparse` output, continuous output model | `integrate_*` observers, `integrate_times` | `saveat`, `dense`, `tstops` | `tout` + interpolation |
| Backward time | yes (explicit and stiff drivers, events, observers/samplers/segments, hybrids) | yes | yes | yes | yes | yes |
| Diagnostics | `StopReason`, exact `nfev`, `steps`, `rejected`, `dt_next` | `status`, `message`, `success`, `nfev` | `Result<Stats, IntegrationError>` | exceptions / `no_progress` | `retcode` | return codes |
| Symplectic mechanics | symplectic Euler, Verlet, Yoshida-4, Yoshida-6, Hermite interpolation | - | - | symplectic Euler, RKN | symplectic methods | ARKODE `SPRKStep` |
| N-body gravity helpers | `Body`, `nbody_accel`, `nbody_step`, `nbody_energy` (softened, allocation-free) | - | - | - | separate `NBodySimulator` | - |
| Allocation-free steps | yes, verified with `@budget` | no | output `Vec`, state dependent | depends on containers | allocates by default (static states can reduce) | user vectors, solver allocates |

## Ecosystem notes

- **SciPy 1.18.1 `solve_ivp`** (`scipy/integrate/_ivp/`): the `RK45` dense-output weights used by
  `sim.Dense` are the same quartic polynomial (`RK45.P`), and `DOP853`'s stage matrix, error
  vectors and degree-7 interpolant come from `dop853_coefficients.py` (pinned commit in
  `src/dop853.blood`, tied to SciPy 1.18.1). SciPy reports events as zeros of a continuous
  `event(t, y)` with `terminal` and `direction`, located on the dense solution;
  `sim.locate_event` / `rk45_event` and `sim.locate_event853` / `rk853_event` follow the same
  shape for the DOPRI5 and DOP853 dense outputs, and `rk45_hybrid`/`rk853_hybrid` add state resets
  on DOPRI5 and DOP853. SciPy's step controller uses safety/clamp factors and an initial-step
  heuristic without a PI history term. Stiff methods (`Radau`, `BDF`, `LSODA`) need Jacobians and
  linear solves.
- **Rust `ode_solvers` 0.6.3**: the current crate exposes `Rk4` (fixed step), `Dopri5` and
  `Dopri853` with dense output orders 4 and 7, a PI controller (default `beta = 0.04`),
  `OutputType::{Dense, Sparse}`, `ContinuousOutputModel`, and a
  `Result<Stats, IntegrationError>` return. `sim` covers the method set and per-step dense
  output, but does not stitch a `ContinuousOutputModel` across steps.
- **Boost.Odeint (Boost 1.93.0)**: separates steppers from `integrate_const`,
  `integrate_n_steps`, `integrate_adaptive`, `integrate_times` and `integrate` with observer
  callbacks; dense output and controlled steppers are concepts, and symplectic Euler/RKN and
  Rosenbrock4/implicit Euler are provided. `rk45_each`/`rk853_each`, `rk45_times`/`rk853_times`
  and `rk45_segments`/`rk853_segments` are the small equivalents of observer, times-sampler and
  buffered-segment drivers (`rk853_segments` includes the three dense-stage evaluations per
  accepted segment in `nfev`).
- **DifferentialEquations.jl 8.1.2**: the largest solver suite (`Tsit5`, `Vern7`/`9`, `DOP853`,
  `Rodas5P`, `KenCarp4`, `Radau`, `BDF`, ...), with `ContinuousCallback` /
  `VectorContinuousCallback`, `DiscreteCallback`, `terminate!`, and `saveat`/`dense`/`tstops`.
  `sim.rk45_hybrid`, `sim.rk45_hybrid2`, `sim.rk45_hybrid3`, `sim.rk853_hybrid`,
  `sim.rk853_hybrid2` and `sim.rk853_hybrid3` cover state resets (`Continue`/`Stop`/`Reset`)
  with a configurable root-at-start probe. Both DOPRI5 and DOP853 support up to three named
  events with independent directions and report the fired event index; larger counts use the
  documented product-event callback shape. A vector callback API is not shipped.
- **SUNDIALS 7.9.0 CVODE/ARKODE**: the stiff reference. CVODE uses variable-order BDF/Adams with
  Newton iterations and preconditioned Krylov or direct linear solvers, plus `CVodeRootInit` for
  rootfinding and `CVodeGetDky` for dense output; ARKODE adds explicit/implicit-EXplicit
  Runge-Kutta, `SPRKStep` for symplectic systems, rootfinding, pluggable `SUNAdaptController`
  controllers and Hermite/Lagrange dense output. `sim.ros23`, `sim.ros23_jf`, `sim.ros23_ap`
  and `sim.rodas4` (docs/STIFF.md) are the small first step toward this: L-stable order-2 and
  order-4 Rosenbrock with forward-difference Jacobians for
  `f64`/`f32`/`DVec2`/`DVec3`/`Vec2`/`Vec3`, a matrix-free BiCGSTAB path for `InnerProduct`
  states, a step-adaptive right preconditioner factored once per attempt via
  `AdaptivePreconditioner<M>`, a six-stage fourth-order Rodas4 method (direct, BiCGSTAB and
  adaptive-preconditioned), and an eight-stage fifth-order Rodas5 method (direct, BiCGSTAB and
  adaptive-preconditioned).

## Measured notes

- Baseline `b204cfb` (v0.3.0): DOP853 at `rtol = 1e-12`, `atol = 1e-14` took 8 accepted steps vs
  68 for DOPRI5 on `y' = y` over `[0, 1]`; 56 vs 802 accepted steps on the harmonic oscillator
  over `[0, 10]`. DOP853 fixed-step error ratios were about 237 for `N = 4` vs `8`, and
  dense-output interpolation error ratios about 263 on halving `dt` (order 8).
- Shipped code at v0.17.0: on Prothero-Robinson over `[0, 1]` at `rtol = 1e-6`, `atol = 1e-9`,
  `rk45` took 30,242 steps at `lambda = -1e5` vs 645 for `ros23`; at `lambda = -1000`, `rk45`
  took 359 vs 408 for `ros23`. See [STIFF.md](STIFF.md) for the full table, method notes and
  limitations; [BENCHMARKS.md](BENCHMARKS.md) records current `blood bench` baselines.

## Sources

- SciPy `solve_ivp`: https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html
- SciPy RK45: https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.RK45.html
- SciPy `_ivp/rk.py`: https://github.com/scipy/scipy/blob/main/scipy/integrate/_ivp/rk.py
- SciPy `_ivp/dop853_coefficients.py`: https://github.com/scipy/scipy/blob/main/scipy/integrate/_ivp/dop853_coefficients.py
- Rust `ode_solvers`: https://docs.rs/ode_solvers/latest/ode_solvers/
- Boost.Odeint steppers: https://www.boost.org/doc/libs/latest/libs/numeric/odeint/doc/html/boost_numeric_odeint/odeint_in_detail/steppers.html
- Boost.Odeint integrate functions: https://www.boost.org/doc/libs/latest/libs/numeric/odeint/doc/html/boost_numeric_odeint/odeint_in_detail/integrate_functions.html
- DifferentialEquations.jl callbacks: https://docs.sciml.ai/DiffEqDocs/stable/features/callback_functions/
- DifferentialEquations.jl ODE solvers: https://docs.sciml.ai/DiffEqDocs/stable/solvers/ode_solve/
- SUNDIALS CVODE: https://computing.llnl.gov/projects/sundials/cvode
- SUNDIALS CVODE mathematics: https://sundials.readthedocs.io/en/latest/cvode/Mathematics_link.html
- Shampine & Reichelt, "The MATLAB ODE Suite" (1997), open-access copy: https://hal.science/hal-01333731
