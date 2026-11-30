# Matrix Backends

This page describes the matrix backends as they exist in the code today. It does not describe planned work; see `docs/RELEASE_1.1.md` for that.

## What exists

The `matrix` module defines a `MatrixOps` trait and three implementations, each behind a Cargo feature:

| Feature | Implementation | Builds on its own? |
| --- | --- | --- |
| `naive-matrix` (default) | `NaiveBackend`, hand-written pure Rust | Yes. This is the backend every build uses. |
| `nalgebra` | `NalgebraBackend` | No. `--no-default-features --features std,nalgebra` fails because the filters are bounded on `KalmanScalar` only, not `nalgebra::RealField`. |
| `blas-backend` | `NdarrayBackend` over `ndarray` | No. It fails for the same reason (`ndarray::ScalarOperand`), and it calls into `ndarray-linalg`, which this feature does not enable. |

When `naive-matrix` is enabled alongside another backend, `naive-matrix` is selected. Enabling `nalgebra` on top of the default features therefore compiles, but it does not change which backend the filters use. It does enable `StaticKalmanFilter` and the static variants of `UnifiedKalmanFilter`.

Making the other backends selectable is tracked for 1.1 (see `docs/RELEASE_1.1.md`, decision D2).

No benchmark in the repository compares the backends, so this crate makes no claim about their relative speed.

## OpenBLAS provider features

`openblas-system` and `openblas-static` enable `ndarray-linalg` with the matching OpenBLAS provider. They do not, by themselves, select the ndarray backend.

- `openblas-system` links the system OpenBLAS. On Debian or Ubuntu install it with `sudo apt-get install libopenblas-dev`.
- `openblas-static` builds OpenBLAS from source and needs a C and Fortran toolchain. No CI job builds it.

Enable at most one of them: both together cause linker conflicts. For the same reason `cargo build --all-features` is not a supported invocation.

The manifest does not define features for Intel MKL, Apple Accelerate, netlib or BLIS.

## OpenCV

The `opencv` feature only pulls in the `opencv` crate; no code in `src/` uses it. If the binding generator cannot find the C++ standard library headers on your machine, set `CPLUS_INCLUDE_PATH` in your own environment, for example:

```bash
export CPLUS_INCLUDE_PATH="/usr/include/c++/13:/usr/include/x86_64-linux-gnu/c++/13"
```

Adjust the version to match `g++ --version`.

## Testing the backend layer

```bash
# Default build (naive backend)
cargo test --lib matrix::

# Naive backend without the other defaults
cargo test --no-default-features --features std,naive-matrix --lib matrix::
```

## References

- [ndarray-linalg](https://docs.rs/ndarray-linalg/)
- [nalgebra](https://docs.rs/nalgebra/)
- [OpenBLAS](https://www.openblas.net/)
