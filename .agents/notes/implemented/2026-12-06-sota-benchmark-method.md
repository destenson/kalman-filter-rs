# Agent Note: Benchmark method in the SOTA review

Status: implemented

## Problem

[docs/SOTA.md](../../../docs/SOTA.md) ranks `kalman_filters` against Rust crates and libraries in seven other languages. A ratio between two timings only means something when both come from the same machine, under the same conditions, timing the same arithmetic. Some languages also have no library that exposes a single predict-and-update step, so their numbers measure something slightly different.

## Decision

Every timing in the review comes from one machine, an AMD Ryzen Threadripper PRO 3955WX, with each benchmark process pinned to one core and every BLAS library limited to one thread. The Rust crates are timed with criterion. Every other language uses the same loop: a 0.5 s warm-up, 40 samples of about 50 ms, the median per iteration, and the mean of two runs (the median of four runs for Java). The review states both methods and how far they differ for `kalman_filters`.

Every library must pass an agreement check (the same final state and covariance as the Rust crates after 200 steps) before its timing is published, and any difference is stated beside the tables.

Where the measurement differs from one predict and one update through a library, the row says so in its label: the Octave rows are a hand-written loop, and the R rows are the per-step cost of a 200-step batch call. A library bug that stops a row from running is worked around with the smallest change to the library's own code and documented in the setup, not left as a blank cell.

## Alternatives considered

Keeping results from different machines in separate tables, each with its own `kalman_filters` reference, was used briefly when Julia, Octave and R could only run on a different machine. It was replaced because a reader could not rank two libraries measured on different machines against each other.

Timing every language with criterion-style statistics was not attempted: criterion is Rust-only, and reproducing its estimator in seven languages would be more code than the benchmarks themselves. The two methods agree within about 13% for `kalman_filters`.

## Consequences

The whole table must be re-run whenever the machine changes; numbers cannot be added piecemeal from another machine. The benchmark programs live outside this repository, so the tables are backed by the method described in words beside them rather than by code a reader can run from here.
