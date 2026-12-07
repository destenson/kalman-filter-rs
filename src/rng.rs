//! The random number generator the particle and ensemble filters draw from.
//!
//! Unseeded filters draw from `rand::thread_rng`, which needs rand's OS
//! random source. It is available with the `thread-rng` feature, and on every
//! target that has an OS other than bare WebAssembly, where rand's `std` is
//! always on. Elsewhere every filter must be seeded.

pub(crate) use source::{FilterRng, RngHandle};

#[cfg(any(
    feature = "thread-rng",
    not(any(target_os = "none", all(target_family = "wasm", target_os = "unknown")))
))]
mod source {
    use rand::rngs::StdRng;
    use rand::{thread_rng, RngCore, SeedableRng};

    /// The thread-local generator, unless the filter's builder was given a seed.
    #[derive(Default)]
    pub(crate) struct FilterRng(Option<StdRng>);

    impl FilterRng {
        /// A `StdRng` seeded with `seed`, or the thread-local generator for `None`.
        pub(crate) fn from_seed(seed: Option<u64>) -> crate::KalmanResult<Self> {
            Ok(Self(seed.map(StdRng::seed_from_u64)))
        }

        /// The generator to draw from for one step.
        pub(crate) fn handle(&mut self) -> RngHandle<'_> {
            match &mut self.0 {
                Some(rng) => RngHandle::Seeded(rng),
                None => RngHandle::Thread(thread_rng()),
            }
        }
    }

    /// A borrowed seeded generator or the thread-local one.
    pub(crate) enum RngHandle<'a> {
        Thread(rand::rngs::ThreadRng),
        Seeded(&'a mut StdRng),
    }

    impl RngCore for RngHandle<'_> {
        fn next_u32(&mut self) -> u32 {
            match self {
                Self::Thread(rng) => rng.next_u32(),
                Self::Seeded(rng) => rng.next_u32(),
            }
        }

        fn next_u64(&mut self) -> u64 {
            match self {
                Self::Thread(rng) => rng.next_u64(),
                Self::Seeded(rng) => rng.next_u64(),
            }
        }

        fn fill_bytes(&mut self, dest: &mut [u8]) {
            match self {
                Self::Thread(rng) => rng.fill_bytes(dest),
                Self::Seeded(rng) => rng.fill_bytes(dest),
            }
        }

        fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), rand::Error> {
            match self {
                Self::Thread(rng) => rng.try_fill_bytes(dest),
                Self::Seeded(rng) => rng.try_fill_bytes(dest),
            }
        }
    }
}

#[cfg(not(any(
    feature = "thread-rng",
    not(any(target_os = "none", all(target_family = "wasm", target_os = "unknown")))
)))]
mod source {
    use crate::prelude::*;
    use crate::KalmanError;
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    /// A seeded generator: without `thread_rng` every filter needs a seed.
    pub(crate) struct FilterRng(StdRng);

    /// The generator a step draws from.
    pub(crate) type RngHandle<'a> = &'a mut StdRng;

    impl FilterRng {
        /// A `StdRng` seeded with `seed`. There is no generator for `None`, so
        /// the builder reports the seed as a missing field.
        pub(crate) fn from_seed(seed: Option<u64>) -> crate::KalmanResult<Self> {
            seed.map(|seed| Self(StdRng::seed_from_u64(seed)))
                .ok_or_else(|| KalmanError::BuilderIncomplete("seed".to_string()))
        }

        /// The generator to draw from for one step.
        pub(crate) fn handle(&mut self) -> RngHandle<'_> {
            &mut self.0
        }
    }
}
