# Agent Note: Per-machine benchmark tables in the SOTA review

Status: implemented

## Problem

The Rust and other-language tables in [docs/SOTA.md](../../../docs/SOTA.md) were measured on a 4-core Intel Xeon virtual machine. Julia, Octave and R could only be installed on a different machine, a Threadripper workstation. A time measured on one machine cannot be divided by a time measured on the other: `kalman_filters` 1.1.1 itself runs 1.2 to 1.8 times slower on the workstation than on the virtual machine for this scenario.

## Decision

Each machine gets its own set of tables, and every set includes `kalman_filters` measured on that machine. The factor in brackets is relative to that same-machine reference and is never compared across sets. The workstation tables time every language, the Rust reference included, with one loop: a 0.5 s warm-up, 40 samples of about 50 ms, the median per iteration, the mean of two runs, each process pinned to one core and BLAS limited to one thread.

Octave has no Kalman filter library with a predict and update step, so its rows time a hand-written loop and are labelled that way. R's FKF, KFAS and dlm only filter a whole series per call, so their rows are the per-step cost of a 200-step call and are labelled that way.

## Alternatives considered

Adding the workstation numbers to the existing tables with a factor against the virtual-machine numbers was rejected, because the factor would mostly measure the difference between the machines.

Scaling the workstation numbers by the ratio of the two `kalman_filters` timings was rejected, because that ratio differs by filter and size (1.2 to 1.8), so any single scale factor would be wrong for most cells.

## Consequences

Until every library is re-run on one machine, a reader cannot rank, for example, FKF against FilterPy directly; both are only ranked against `kalman_filters`. The benchmark programs for both sets live outside this repository, so the tables are backed by the method described in words beside them rather than by code a reader can run from here.
