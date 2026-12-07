# AGENTS.md

Standing orders for work in this repository. Each rule is one or two lines and links the file that owns the detail. [README.md](README.md) says what the crate provides for users; [TODO.md](TODO.md) holds long-term directions.

## Layout

```
src/            filters, kernels, validation, feature-gated backends
tests/          spec_* pin a documented promise; audit_* check the public API holds up
examples/       runnable programs, one per filter family
benches/        criterion benchmarks
docs/           the state-of-the-art review and post-mortems
.agents/        Agent Notes and project skills
```

## Where work lives

- This repository records decisions, not work in progress. [TODO.md](TODO.md) holds long-term directions only; a queue of tasks belongs wherever the work is actually tracked, not here.
- A non-trivial change adds or updates an Agent Note in the same commit. What counts as non-trivial, where the note goes, and its required sections are in [.agents/notes/README.md](.agents/notes/README.md). Mechanical edits are exempt.
- If you are about to explain *why* a choice was made, that explanation goes in an Agent Note, not in a test comment or a code comment.
- A bug that reached a release, was hard to find, and was hard to find *because of a gap in tests or tooling* gets a post-mortem in [docs/postmortem/](docs/postmortem/README.md).

## Do not weaken these promises

Each is pinned by a named test. A change that breaks one is a regression.

- Construction rejects a non-finite input, an asymmetric or non-positive-semi-definite covariance, and a zero dimension with an error instead of repairing it: `spec_change_rejects_non_finite_construction_inputs`, `spec_change_rejects_asymmetric_initial_covariance`, `spec_change_rejects_asymmetric_or_indefinite_measurement_noise`, `spec_change_zero_dimensions_are_rejected_without_panic` in [tests/spec_linear_kf.rs](tests/spec_linear_kf.rs).
- With the `strict` feature, a predict or update never commits a non-finite estimate, and a refused update leaves the filter unchanged: `spec_change_predict_never_commits_non_finite_estimate`, `spec_change_update_never_commits_non_finite_estimate` (ignored without `strict`). A refused update always leaves the filter unchanged.
- The covariance stays symmetric and positive semi-definite through ill-conditioned updates: `spec_change_covariance_stays_psd_ill_conditioned_f64` and its `f32` twin.
- Nothing reachable from the public API panics on bad input: [tests/audit_inputs_and_panics.rs](tests/audit_inputs_and_panics.rs).
- The innovation covariance is factored and solved, never inverted ([src/kernels.rs](src/kernels.rs)). With the `stable-update` feature (on by default), the Joseph-form update with a PSD check is the default; it can be turned off through `UpdateOptions` ([src/types.rs](src/types.rs)).

## Code conventions

- Filters are generic over `KalmanScalar`, never over a concrete float. Every code path must compile with `--no-default-features --features libm` as well as with `std`; CI builds both, including the bare-metal targets.
- A new optional dependency is a named feature. A feature may be on by default only when turning it off changes nothing but speed. The one exception is `stable-update`, which selects the default update ([its note](.agents/notes/implemented/2026-12-06-stable-update-feature.md)).
- Fallible constructors are named `try_new` and return `KalmanResult`. The builder's `build` validates dimensions and returns `Result`.
- An ignored test states why in words, and names the issue that owns it: `#[ignore = "DES-153: 1.x allocates on every predict/update"]`. The words have to make sense without the issue. Never delete a `spec_change_*` test to make a change pass; change the note and the test together, and say so in the Agent Note.
- Do not add a dependency to delete a few lines. Add one when it deletes a whole implementation and the tests that covered it.
- Prefer `rg` over `grep` in any script or instruction you write.

## Writing

- [.agents/skills/prose-standard/SKILL.md](.agents/skills/prose-standard/SKILL.md) governs every document, comment, and commit message here: plain words, current state rather than change history, one home per fact.
- Documents and comments describe what is true now. A status report, a phase marker, or a "still to do" list inside a committed document goes stale and lies; record the decision in an Agent Note and let the tests carry the status.
- One line per paragraph in Markdown. Numbered lists only where the order carries meaning.
- Anyone who works here reads these files. Do not name the services, accounts, paths, or tools that track your own work; state the rule without the tool.

## Before you push

- [.agents/skills/check-before-push/SKILL.md](.agents/skills/check-before-push/SKILL.md) picks the smallest check that would actually fail for the regression you just made. CI owns the full feature matrix; do not run it locally for every change.
- Nothing checks these instructions, the notes, or the docs mechanically. A note you write and a link you move are checked by reading them against [.agents/notes/README.md](.agents/notes/README.md); do that before you commit.

## Editing these instructions

Keep every rule self-contained and short, and link the file that explains it. If a rule needs a paragraph, it belongs in the linked file. Nothing enforces a length here, so treat a root file that no longer fits on a screen as the signal to move detail out.
