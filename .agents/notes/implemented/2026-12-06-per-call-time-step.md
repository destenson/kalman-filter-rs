# Agent Note: A per-call time step for the nonlinear and particle filters

Status: implemented

## Problem

The nonlinear filters fix the time step `dt` at construction and pass it to `NonlinearSystem::state_transition` on every predict. Irregular sampling, out-of-sequence measurements and continuous–discrete filtering need a different step on each call, and `predict` takes no argument.

## Decision

`predict_dt(dt)` on `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `CubatureKalmanFilter` and `ExtendedInformationFilter`, `predict_dt(motion_model, dt)` on `ParticleFilter`, and `forecast_dt(dt)` on `EnsembleKalmanFilter` run one step with `dt` and leave the stored `dt` unchanged. Each swaps `dt` into the filter, runs the existing step, and restores it, so the step itself has one implementation. With the `parallel` feature, `predict_dt_par` and `forecast_dt_par` do the same for each `_par` step.

The process noise is used as stored. A caller whose process noise depends on the step sets it before the call.

A `dt` that is not finite and greater than zero returns `KalmanError::InvalidParameter` and changes nothing ([src/validation.rs](../../../src/validation.rs)). A caller with a reason for such a step sets the public `dt` field and calls `predict`, which does not check it. All the new methods return `KalmanResult<()>`, including those whose `predict` or `forecast` returns nothing; those still only log a step skipped for a non-finite result, as `predict` does.

The linear `KalmanFilter`, `StaticKalmanFilter` and `InformationFilter` have no `predict_dt`: their step is inside the transition matrix and process noise, so a bare `dt` means nothing to them.

## Alternatives considered

Replacing the stored `dt` on each call lost because later calls to `predict` would silently use the last per-call step, and the public `dt` field already serves a permanent change.

Taking the process noise per call, `predict_dt(dt, q)`, lost because it makes every caller with a fixed process noise pass it again, while setting the public field covers the callers whose noise depends on the step.

Reusing an existing `KalmanError` variant for a bad `dt` lost because none describes a bad argument. Matching each filter's `predict` return type lost because a bad `dt` would then be logged and ignored on three of the six filters.

Making plain `predict` parallel whenever the `parallel` feature is on is a separate design question; the `_dt_par` methods follow the existing opt-in `_par` design.

## Consequences

`KalmanError` gains a variant, which breaks exhaustive matches; the changelog lists it under "Changed behaviour". The swap-and-restore relies on the step never panicking, which the no-panic promise in [AGENTS.md](../../../AGENTS.md) already requires. Process noise that depends on the step is the caller's job until a model interface can supply it.
