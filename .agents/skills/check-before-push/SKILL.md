---
name: check-before-push
description: Use before committing or pushing in this repository, or before claiming a change is verified, to pick the smallest set of cargo commands that would actually fail for the regression just made instead of running the whole feature matrix.
---

# Checks before a push

CI owns the full matrix: two toolchains, each feature alone, bare-metal targets, clippy. Running all of it locally for every change wastes time and still proves less than CI does. Run the narrowest check that would fail if this change were wrong.

## Start from what changed

- **Only instructions, notes, or docs.** No cargo command reads these files, so run nothing: no test or build can fail for a typo in a note. Check the note against `.agents/notes/README.md` and confirm any link you added resolves, then commit.
- **One filter's behavior.** Run its test file, or the single test: `cargo test --test spec_linear_kf` or `cargo test spec_change_update_never_commits_non_finite_estimate`. Add the neighboring file when the change reaches a shared helper in `src/kernels.rs`.
- **Numerics in the shared kernels, `src/validation.rs`, or `src/types.rs`.** That is the linear core for every variant: `cargo test` in full, because unscented, ensemble, and information filters all route through it.
- **A feature-gated path.** Build and test that feature by name: `cargo test --features nalgebra`, `--features parallel`, `--features serde`. A path that must compile without `std` also needs `cargo test --no-default-features --features libm --lib` and, if it is reachable from a `no_std` build, a bare-metal `cargo build --target thumbv7em-none-eabihf --no-default-features --features libm`.
- **Public items or doc comments.** `cargo doc --no-deps` plus `cargo test --doc`. Broken intra-doc links and bad examples fail there and nowhere else.
- **Benchmark code.** `cargo bench --no-run`. Never `cargo bench` itself as a check; it measures, and a number you did not intend to compare is noise.

Add `cargo clippy --all-targets -- -D warnings` when the change is more than a few lines of code, since CI rejects warnings and it is cheaper to find them here.

## What a check is for

A check is worth running when you can say which failure it would catch. If you cannot name one, skip it — that is not laziness, it is what keeps the local loop short enough to be run at all.

Do not repeat a check that already passed for the same tree. If a later edit touched only files that check does not read, the result stands.

## Report what actually ran

Say which commands ran and what they output. Keep three cases apart:

- Ran and passed.
- Ran and failed, with the failure.
- Not run, and why.

"The tests pass" is wrong when the failing test was filtered out, when a feature was not enabled, or when the check was never run because it takes ten minutes. A number with its command attached is useful; a verdict without one is not.

## When a check fails for an unrelated reason

Say so and stop, rather than fixing it quietly in the same change. An unrelated fix mixed into a focused change is the thing a later reader cannot untangle.
