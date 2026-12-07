# Agent Note: Buffer-writing model methods on NonlinearSystem

Status: implemented

## Problem

Every method of `NonlinearSystem` ([src/types.rs](../../../src/types.rs)) returns a `Vec`, so each extended filter step allocated at least four vectors for the model's outputs, and each unscented or cubature step allocated one per sigma point. At n = 4 the four allocations were about a quarter of an `ExtendedKalmanFilter` predict and update, and they made allocation-free operation impossible for any nonlinear filter.

## Decision

The trait has four provided methods, `state_transition_into`, `measurement_into`, `state_jacobian_into` and `measurement_jacobian_into`, each writing into an `out` slice of the documented length. Their default bodies call the matching `Vec` method and copy the overlapping entries, so a model that returns the wrong length cannot make a step panic. The `Vec` methods stay required.

`ExtendedKalmanFilter` calls the `_into` methods with buffers from its `Workspace` ([src/kernels.rs](../../../src/kernels.rs)): the state goes straight into the candidate state, the predicted measurement into the innovation buffer, and the Jacobians into a buffer the workspace lends with `take_jacobian` and gets back with `put_jacobian`. The numerical-Jacobian strategy still allocates and copies into that buffer. `transform_points`, used by the unscented and cubature filters, passes each point's output buffer to the model; its `parallel` version still allocates one output per point. The extended information filter is unchanged.

With a model that implements all four, an `ExtendedKalmanFilter` makes no allocations in steady state (`ekf_with_into_methods_does_not_allocate_in_steady_state`) and a predict and update at n = 4 drops from 452 to 321 ns with the checked update. Results are bit-for-bit the same whichever methods a model implements (`ekf_into_methods_give_the_same_results`, `ukf_into_methods_give_the_same_results` in [tests/model_into_methods.rs](../../../tests/model_into_methods.rs)).

## Alternatives considered

Giving the `Vec` methods default bodies that call the `_into` methods, as well as the reverse, would let a new model implement only one set, but a model that implements neither would compile and recurse forever at run time.

A separate opt-in trait with the `_into` methods would keep `NonlinearSystem` as it was, at the price of a second trait to learn and more generic plumbing in every filter to detect it.

Changing the existing methods to take an output buffer would remove the copy for everyone but breaks every model, which is too large a break for 1.x.

## Consequences

Existing models work unchanged, but they now pay for a copy of each output on top of the allocation, about 20 ns per `ExtendedKalmanFilter` cycle at n = 4. A model with a wrong-length output no longer panics; the overlapping entries are used and the rest of the buffer keeps whatever it held. Implementing the `_into` methods means writing the model twice, once per set, unless the `Vec` methods call the `_into` ones.
