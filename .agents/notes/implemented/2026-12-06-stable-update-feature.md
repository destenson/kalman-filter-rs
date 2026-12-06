# Agent Note: The stable-update feature selects the default update

Status: implemented

## Problem

`UpdateOptions` lets a filter choose between the checked update (Joseph form and a PSD check) and the fast one (`P = P - K(HP)`, no check). The checked one costs about 2n³ flops more per update, and the fast one is planned to become the default in the next major release. Users need a way to pick the default for a whole build, and the switch must not let one crate in a dependency graph silently weaken another crate's updates.

## Decision

The `stable-update` Cargo feature selects the default. With it, `UpdateOptions::new()` and `UpdateOptions::default()` return `UpdateOptions::checked()`; without it they return `UpdateOptions::fast()` ([src/types.rs](../../../src/types.rs)). The feature is in `default`, so builds with default features behave as before. The presets themselves, explicit options on a filter, and `update_with` do not depend on the feature.

The feature turns on the safe preset rather than the fast one because Cargo unifies features: turning it on anywhere in a dependency graph can only make updates safer, and no crate can switch another crate to the fast update.

This is an exception to the rule that a default feature may only change speed when turned off. Turning `stable-update` off changes what an ill-conditioned update does, and that is the point of the feature.

## Alternatives considered

A `fast-update` feature that selects the fast preset lost because feature unification would let any dependency turn it on and silently remove the safeguards from every other user of the crate in that build.

Changing the default with no feature, only through `UpdateOptions`, lost because it gives no way to choose the default for a whole build, and every filter constructed by a library would have to expose its options.

## Consequences

Builds with `default-features = false`, including the `no_std` build with `--no-default-features --features libm`, get the fast update unless they add `stable-update`. The changelog lists this under "Changed behaviour". The default features are planned to drop `stable-update` in the next major release, which makes the fast update the default with no further code change.

Tests that pin a safety promise build their filters with `UpdateOptions::checked()` explicitly, so they hold in every build; only the tests about what the default is depend on the feature, with one variant for each side.
