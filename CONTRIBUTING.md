# Contributing

Thanks for helping improve `sim`. This is a pre-1.0 Blood package; APIs may change between
minor releases, and every change should keep the gates in this file green.

## Setup

Requirements: Blood `0.0.28` (or the version used by CI), Clang 16+, and the platform linker
requirements from the [Blood install guide](https://github.com/anomalyco/blood). On Windows,
install the release archive with the official `install.ps1`.

From the repository root:

```sh
blood check
blood lint
blood test
blood test --release
blood run examples.orbit.main
blood run examples.bounce.main
blood run examples.lorenz.main
blood run examples.nbody.main
blood run examples.stiff.main
blood bench -k bench_ --samples 3 --warmup-ms 50 --min-ms 50
```

## Layout and boundaries

- `src/` holds the library modules (namespace `sim`). `src/tests/` holds the hermetic tests in
  `namespace sim.tests`. `src/bench.blood` holds the `bench_*` functions discovered by
  `blood bench`; `src/times.blood`, `src/segments.blood`, `src/nbody.blood` and
  `src/stiff.blood` build on the shared helpers without changing them. Stiff method notes and
  limits live in `docs/STIFF.md`.
- `adaptive.blood` owns `Options`, `Report`, `StopReason`, `step_factor`, `first_step`,
  `cap_step`, `rk45_attempt` and the DOPRI5 driver. `observe.blood`, `times.blood`,
  `events.blood` (DOPRI5 and DOP853 event helpers), `hybrid.blood`, `dop853_hybrid.blood`,
  `stiff.blood` and `dop853.blood` reuse those private helpers; signature changes must update
  every caller and all driver tests.
- `docs/ARCHITECTURE.md` documents the shared helper contracts and driver invariants. Keep it
  current when you change them.
- `examples/` is a separate workspace member with its own `package.blood`; examples depend on
  `sim` through the workspace `.Path` dependency. Do not import them from the library.
- `docs/` holds architecture, comparison, roadmap, loop protocol (`LOOP.md`) and the issue
  ledger (`ISSUES.md`). `CHANGELOG.md` gets an entry for every released change.

## Benchmarks and baselines

The full gate runs a fast benchmark smoke (`blood bench -k bench_ --samples 1 --warmup-ms 10
--min-ms 10`). For a more stable local measurement and regression check:

```sh
blood bench -k bench_ --samples 3 --warmup-ms 50 --min-ms 50
```

A recorded baseline, its environment and the optional `--compare` workflow live in
[docs/BENCHMARKS.md](docs/BENCHMARKS.md). The compare step is deliberately **not** part of CI:
timings are noisy on shared runners and across machines. Copy the committed baseline JSON to a
temporary path outside the checkout before passing it to `--compare` (required on some Windows
D: checkouts). Treat a regression as a prompt to investigate with interleaved runs on the same
machine and toolchain.

## Adding a feature

1. Write down the public shape first: types, fields, preconditions (`requires`), diagnostics
   (`stop`, `nfev`) and how it behaves on zero spans, backward time and non-finite inputs.
2. Add tests in `src/tests/` that assert observable behavior against closed-form solutions,
   reference values, convergence-order ratios or allocation budgets. Do not pin controller
   constants or a single phase unless the constant is part of the documented contract.
3. Keep zero allocations on hot paths and cover new paths with `@budget(max_heap_allocs: 0)`.
4. Update `README.md` for user-facing behavior, `docs/ARCHITECTURE.md` for internal contracts
   and `CHANGELOG.md` for the release.
5. Run the full gate above, plus `blood run` for any example you touched.

## Tests and helpers

- Test files are `src/tests/*_tests.blood` in `namespace sim.tests`.
- Shared helpers live in one file each: `near` in `ode_tests.blood`; `exp_field`,
  `oscillator_field`, `nan_field`, `inf_field`, `zero_field` in `adaptive_tests.blood`;
  `harmonic_accel`, `harmonic_field`, `forced_accel` in `mechanics_tests.blood`.
- Feature-specific helper names get a prefix (`dop853_`, `hybrid_`) to avoid duplicate
  definitions when files merge.
- `requires` clauses can only use plain comparisons/arithmetic on `f64`; use the private
  `finite(x)` helper in `adaptive.blood` instead of `std.f64.is_finite`.

## Style

- Follow `blood guide style` and `blood guide naming`. Generic steppers take `S: Space + Copy`;
  use method syntax on `Space` values (`y.add(k.scale(dt))`). Document every public item with
  `///` comments, including fields and error conditions.
- Drive free functions with named functions or inline closures whose parameter types are pinned
  by the call. Stored closures cannot capture in Blood.
- Keep diffs focused. Do not mix a refactor with a behavior change in the same commit.

## Releasing

1. Bump `version` in `package.blood` and add the `CHANGELOG.md` entry.
2. Run the full gate in debug and release.
3. Commit, tag `vX.Y.Z`, and push `main` and the tag.
4. Verify a fresh consumer:

```sh
blood pkg add github:liulawrence2002/blood-sim@vX.Y.Z --name sim
blood pkg add math   # only if the consumer names math.* types directly
```

## Stiff solver work

ROS23 (`src/stiff.blood`) is shipped and documented in `docs/STIFF.md`. The remaining work is
precision-aware inner tolerances and preconditioning, `Implicit` impls for single-precision and
`Particle` states, user-supplied Jacobian/JVP hooks, dense output/events, and later
higher-order stiff methods; see `docs/ROADMAP.md` and the issue ledger.
