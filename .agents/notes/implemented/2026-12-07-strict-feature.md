# Agent Note: Per-step finiteness checks behind the strict feature

Status: implemented

## Problem

Every predict and update checked its inputs and results for NaN and infinity: `update` rejected a non-finite measurement, and every step scanned the new state and covariance and refused to commit them if any entry was not finite. These are safety checks beyond the numerics of the filter, they run on every step whether or not the program can ever produce such values, and the crate's direction is that a step does only the work its functionality needs. The other Rust Kalman filter crates measured in docs/SOTA.md run none of them.

## Decision

The `strict` feature, off by default, turns the per-step finiteness checks on. `STRICT` in [src/linalg.rs](../../../src/linalg.rs) is `cfg!(feature = "strict")`, and each check is written `if STRICT && …`, so without the feature the compiler removes it. The checks it covers: the non-finite measurement test at the start of `update` in [src/filter.rs](../../../src/filter.rs) (`KalmanFilter` and `StaticKalmanFilter`) and [src/extended.rs](../../../src/extended.rs); the result test of their predict; the result test of the shared linear update and sigma-point update in [src/kernels.rs](../../../src/kernels.rs), which covers the unscented and cubature filters; and the result test of the particle filter's predict and the ensemble filter's forecast.

These stay on in every build: dimension checks, because without them bad input panics; validation at construction, which runs once; the pivot test of the Cholesky factorisation of S, which the solve needs; the time-step check of `predict_dt`; the finiteness test of an SPD inverse; and the input positions test of `update_localized`. The `stable-update` PSD check ([its note](2026-12-06-stable-update-feature.md)) is unchanged and independent, and it still refuses an update whose covariance contains a NaN or infinity, because the factorisation fails on it.

The tests that pin the finiteness promises (`spec_change_predict_never_commits_non_finite_estimate`, `spec_change_update_never_commits_non_finite_estimate`, `spec_change_update_rejects_non_finite_measurement`, the overflow audits, and the extended, particle and ensemble guards in `tests/non_finite_step_guards.rs`) are ignored without `strict` and run with it. `fast_options_still_reject_bad_measurements` and `pf_par_errors_match_serial` check the non-finite cases only with `strict` and the dimension checks always.

## Alternatives considered

Keeping the checks always on was the previous state. It costs a scan of the state and covariance on every step (about 6 ns of an 88 ns `StaticKalmanFilter` cycle at n = 4) for programs that cannot produce non-finite values, and it was declined in favour of doing only the work the functionality needs.

A runtime switch in `UpdateOptions` would keep the checks compiled in and could not cover predict, which takes no options. A compile-time feature removes the code entirely and covers every step the same way.

Putting the checks under `stable-update` would tie two unrelated safeguards together: the Joseph form and PSD check are numerical robustness, the finiteness checks are input and overflow detection.

## Consequences

Builds without `strict` commit a non-finite measurement or result instead of rejecting it, which is a change from earlier releases that the changelog lists under "Changed behaviour"; with `stable-update` on, a non-finite covariance from an update is still refused. Because Cargo features are additive, any crate in the build that turns `strict` on gives every user the checks. The promise in AGENTS.md now holds with `strict` only.
