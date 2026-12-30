# Continuous goal loop

Goal: keep improving `sim` through small, verified, published units until the open issue ledger
in [ISSUES.md](ISSUES.md) is empty, while recording anything new that turns up.

The loop is run by an OpenCode automation on a fixed interval (every hour). Each firing delivers a
self-contained prompt that says to read `AGENTS.md`, this file and `docs/ISSUES.md`, then resolve
exactly one open issue. Active automation: `sim continuous goal loop` (`aut_2c84efff30012Y56cDHr2Z7hYZ`,
every hour, America/New_York). Pause it from OpenCode's automation controls or ask the loop
session to pause it.

## Operating rules

1. **Sync first, never overwrite.** From the repository root, run
   `git fetch origin`, switch to `main`, `git pull --ff-only`. If `git status --short` is not
   empty, write a `blocked` note in `docs/ISSUES.md` if safe, leave the files alone, and stop.
2. **Check the baseline.** On this Windows checkout prepend
   `C:\Users\liula\AppData\Local\Programs\Blood\bin` to `PATH`, then run `blood check`,
   `blood lint`, `blood test` and `blood test --release`. If `main` is already red, fixing that
   is the issue for this run (record it if missing).
3. **Pick one issue.** Highest priority `open` issue in `docs/ISSUES.md` (P1 before P2 before P3,
   lowest ID first). If none is open, audit the package for a concrete, reproducible improvement
   (see "Finding new issues" below), add it to the ledger, and resolve it if small. Never start
   two issues in one run.
4. **Write the test first.** Add or refine a behavior test in `src/tests/` that fails for the
   missing behavior. Prefer closed-form solutions, convergence-order ratios, exact counts or
   returned fields over internal structure. Every new hot path gets an `@budget(max_heap_allocs:
   0)` test.
5. **Implement the smallest correct change.** Follow `AGENTS.md`, `blood guide style`,
   `blood guide naming`, and `docs/ARCHITECTURE.md` shared-helper contracts. If a private helper
   signature changes, update every driver caller. Keep public items documented with `///`.
6. **Update the docs and version.** Update `README.md` for user-facing effects,
   `docs/ARCHITECTURE.md` / `docs/COMPARISON.md` / `docs/ROADMAP.md` when contracts or status
   change, and add a `CHANGELOG.md` entry. Bump `version` in `package.blood`:
   minor (`0.x.0`) for a new public feature, patch (`0.x.y`) for a fix or docs/test hardening.
   Update the install tag in `README.md` when the version changes.
7. **Full gate before commit.**
   ```sh
   blood check
   blood lint
   blood test
   blood test --release
   blood run examples.orbit.main
   blood run examples.bounce.main
   blood run examples.lorenz.main
   blood run examples.nbody.main
   blood bench -k bench_ --samples 1 --warmup-ms 10 --min-ms 10
   ```
   All must pass. A failed or unverifiable gate means no push.
8. **Commit, tag, push.** Commit on `main` with a focused message, tag `v<version>`, push
   `main` and the tag (`git push origin main` and `git push origin v<version>`). Never force-push
   `main` or move an existing tag. If the push is rejected, pull with rebase, re-run the gate and
   push again.
9. **Record the outcome.** In `docs/ISSUES.md`, set the issue status to `resolved` (or `blocked`
   with the exact reason and next step), add or update its evidence line (commit and tag), and
   append one row to the Run log with date, issue ID, result, commit/tag and the gate summary.
   Commit and push that ledger update with the code change (or as the single commit for a
   blocked/docs-only run).
10. **Leave no debris.** Scratch work goes under
    `C:\Users\liula\AppData\Local\Temp\opencode\loop-<issue>` and stays out of the repository.
    Do not delete user files, do not amend or rewrite pushed history, do not change CI secrets, and
    do not install system packages without recording why in the ledger.
11. **Consumer check when a new tag lands.** In a scratch project run
    `blood pkg add github:liulawrence2002/blood-sim@v<version> --name sim` and a tiny test using
    the changed API (`blood pkg add math` first if it names `math.*` types). Record the result in
    the run log. If GitHub is unreachable, note that and continue; the pushed tag is still the
    deliverable.
12. **No questions.** Make reversible choices, record the tradeoff in the run log, and keep going.
    Stop only for a destructive or externally visible action that is not part of the gate.

## Finding new issues

Add a row to `docs/ISSUES.md` when a run discovers a real defect, missing coverage, stale doc or
useful feature that is out of scope for the current issue. Each row needs: ID (`SIM-###`), priority
(P1 correctness/API gap, P2 feature, P3 polish), status `open`, one-sentence scope, and acceptance
criteria a later run can verify. Do not add speculative refactors without a failing behavior or a
named user-facing improvement.

## Current goal

Take `sim` from 0.6.x to a complete, well-tested continuous-simulation package: finish the
DOP853 event/observer surface, decide the stiff-solver branch, support backward event runs, and
add dense-segment output, one verified release per run. Keep the package pure-Blood, `caps: []`,
allocation-free on hot paths, and documented in `README.md` and `docs/`.
