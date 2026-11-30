# Matrix Backends

This page describes the matrix backends as they exist in the code today, followed by the BLAS providers that are planned but unfinished. The backend design for 1.1 is in `docs/RELEASE_1.1.md`.

## What exists

The `matrix` module defines a `MatrixOps` trait and three implementations, each behind a Cargo feature:

| Feature | Implementation | Builds on its own? |
| --- | --- | --- |
| `naive-matrix` (default) | `NaiveBackend`, hand-written pure Rust | Yes. It is the `DefaultBackend` in every build that compiles. |
| `nalgebra` | `NalgebraBackend` | No. `--no-default-features --features std,nalgebra` fails because the filters are bounded on `KalmanScalar` only, not `nalgebra::RealField`. |
| `blas-backend` | `NdarrayBackend` over `ndarray` | No. It fails for the same reason (`ndarray::ScalarOperand`), and it calls into `ndarray-linalg`, which this feature does not enable. |

When `naive-matrix` is enabled alongside another backend, `naive-matrix` is selected as `DefaultBackend`. Enabling `nalgebra` on top of the default features therefore compiles without changing `DefaultBackend`. It does enable `StaticKalmanFilter`, which uses nalgebra matrices directly: `KalmanFilterBuilder::build()` returns it for (states, measurements) of (1,1), (2,1), (3,1), (4,2) and (6,3), and the Vec-backed filter for other dimensions.

Making the other backends selectable is tracked for 1.1 (see `docs/RELEASE_1.1.md`, decision D2).

No benchmark in the repository compares the backends, so this crate makes no claim about their relative speed.

## OpenBLAS provider features

`openblas-system` and `openblas-static` enable `ndarray-linalg` with the matching OpenBLAS provider. They do not, by themselves, select the ndarray backend.

- `openblas-system` links the system OpenBLAS. On Debian or Ubuntu install it with `sudo apt-get install libopenblas-dev`.
- `openblas-static` builds OpenBLAS from source and needs a C and Fortran toolchain. No CI job builds it.

Enable at most one of them: both together cause linker conflicts. For the same reason `cargo build --all-features` is not a supported invocation.

## Planned BLAS providers (incomplete)

These are unfinished work, not working options. They are kept here so the intended commands are written down.

### Apple Accelerate (macOS)

`Cargo.toml` declares `accelerate = ["blas-src/accelerate"]` in a `[target.'cfg(target_os = "macos")'.features]` table. Cargo does not support target-specific feature tables, so it ignores the table and `--features accelerate` does not resolve yet. Finishing it is tracked as DES-142. The intended usage is:

```bash
# Accelerate ships with macOS, so nothing needs installing
cargo build --features "ndarray-linalg,accelerate"
```

On macOS today you can use Homebrew's OpenBLAS with the existing provider feature:

```bash
brew install openblas
export PKG_CONFIG_PATH="/opt/homebrew/opt/openblas/lib/pkgconfig"
cargo build --features "openblas-system"
```

### Intel MKL and netlib

`Cargo.toml` has commented-out features for `intel-mkl-dynamic-lp64`, `intel-mkl-dynamic-seq`, `intel-mkl-static-lp64`, `intel-mkl-static-seq`, `netlib-system` and `netlib-static`. Once they are enabled, they would be used like the OpenBLAS providers, for example `cargo build --features "intel-mkl-static-lp64"`.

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
