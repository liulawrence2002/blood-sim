# Benchmarks

`src/bench.blood` exposes the `sim.bench_*` functions discovered by `blood bench`: fixed RK4 on
decay, adaptive DOPRI5 on decay and the harmonic oscillator, DOP853 on Lorenz, Verlet and
Yoshida-4 on a circular gravity orbit, three-body leapfrog, and four stiff solvers (ROS23 direct
and matrix-free, Rodas4, Rodas5) on Prothero-Robinson `lambda = -1000` at `rtol = 1e-6`. Each
benchmark hashes values derived from its result so the optimizer cannot elide the solver work, and
all rows report `allocs = 0`, `heap_bytes = 0`.

## Current baseline (2027-01-01)

[`benchmarks/baseline-windows-x86_64-2027-01-01.json`](benchmarks/baseline-windows-x86_64-2027-01-01.json)
was saved with Blood `0.0.30` (`#29ac5249`), release `-O3`, on the same Windows 11 / Intel Core
Ultra 7 165H machine, using `blood bench -k bench_ --samples 5 --warmup-ms 100 --min-ms 100
--save ...`:

| Benchmark | Median ns/iter | p95 ns/iter | Peak RSS |
| --- | ---: | ---: | ---: |
| `sim.bench_rk4_decay` | 1876 | 2607 | 3.8 MiB |
| `sim.bench_rk45_decay` | 2358 | 2491 | 3.8 MiB |
| `sim.bench_rk45_oscillator` | 67108 | 73490 | 3.8 MiB |
| `sim.bench_rk853_lorenz` | 497606 | 561778 | 3.8 MiB |
| `sim.bench_verlet_orbit` | 417394 | 463897 | 3.8 MiB |
| `sim.bench_yoshida4_orbit` | 1013528 | 1964778 | 3.8 MiB |
| `sim.bench_nbody_three_bodies` | 148031 | 265009 | 3.8 MiB |
| `sim.bench_ros23_prothero` | 124691 | 203286 | 3.8 MiB |
| `sim.bench_ros23_jf_prothero` | 278733 | 328121 | 3.8 MiB |
| `sim.bench_rodas4_prothero` | 64455 | 89118 | 3.8 MiB |
| `sim.bench_rodas5_prothero` | 14550 | 16157 | 3.8 MiB |

On the stiff Prothero-Robinson problem at `rtol = 1e-6`, the fifth-order `rodas5` is ~8.6x faster
than `ros23` (direct) and ~4.4x faster than `rodas4`, reflecting the much smaller step count of the
fifth-order L-stable method; the matrix-free `ros23_jf` path pays Krylov iteration cost on this
scalar problem but enables custom states without an `Implicit` factor.

## Recorded baseline

The committed baseline is
[`benchmarks/baseline-windows-x86_64-2026-12-30.json`](benchmarks/baseline-windows-x86_64-2026-12-30.json),
saved on 2026-12-30 with:

```sh
blood bench -k bench_ --samples 5 --warmup-ms 100 --min-ms 100 \
  --save docs/benchmarks/baseline-windows-x86_64-2026-12-30.json
```

Environment:

- Windows 11 Pro 10.0.26300, 64-bit (`x86_64-pc-windows-msvc`)
- Intel Core Ultra 7 165H, 16 cores / 22 logical processors
- Blood 0.0.28 (`#905363dd`), release `-O3`

| Benchmark | Median ns/iter | p95 ns/iter | Peak RSS |
| --- | ---: | ---: | ---: |
| `sim.bench_nbody_three_bodies` | 103554 | 122120 | 4.3 MiB |
| `sim.bench_rk45_decay` | 1916.8 | 2031.6 | 4.3 MiB |
| `sim.bench_rk45_oscillator` | 45269 | 53832 | 4.3 MiB |
| `sim.bench_rk4_decay` | 1287.9 | 1446.6 | 4.3 MiB |
| `sim.bench_rk853_lorenz` | 212753 | 232120 | 4.3 MiB |
| `sim.bench_verlet_orbit` | 183662 | 197016 | 4.3 MiB |
| `sim.bench_yoshida4_orbit` | 553231 | 591992 | 4.3 MiB |

Absolute timings are machine- and load-dependent; use the committed numbers only as a reference
for this toolchain and CPU class.

## Comparing a change

Run the same configuration and compare against the recorded baseline. Copy the baseline to a
temporary path outside the checkout first (some Windows checkouts on non-NTFS drives cannot be
read by `blood bench --compare` from inside the repository):

```sh
# Portable shell; on Windows PowerShell use Copy-Item and $env:TEMP instead.
cp docs/benchmarks/baseline-windows-x86_64-2027-01-01.json /tmp/sim-bench-baseline.json
blood bench -k bench_ --samples 5 --warmup-ms 100 --min-ms 100 \
  --compare /tmp/sim-bench-baseline.json
```

PowerShell equivalent:

```powershell
Copy-Item docs\benchmarks\baseline-windows-x86_64-2027-01-01.json $env:TEMP\sim-bench-baseline.json
blood bench -k bench_ --samples 5 --warmup-ms 100 --min-ms 100 --compare $env:TEMP\sim-bench-baseline.json
```

You can also save a local run with `blood bench -k bench_ --save NAME` and compare a later run
with `--compare NAME`; those named snapshots stay in the local `.blood/` store and are not
committed.

For a quick smoke run on any machine (the same command used by the loop gate):

```sh
blood bench -k bench_ --samples 1 --warmup-ms 10 --min-ms 10
```

**Not a required CI gate.** Benchmarks are noisy on shared runners and across machines, so CI
only runs the fast smoke command above (or none when a runner is too variable). Treat a
`--compare` regression as a prompt to investigate on the same machine with interleaved runs, not
as a merge blocker by itself.
