//! The random number generator the particle and ensemble filters draw from.

use rand::rngs::{StdRng, ThreadRng};
use rand::{thread_rng, RngCore, SeedableRng};

/// The thread-local generator, unless the filter's builder was given a seed.
#[derive(Default)]
pub(crate) struct FilterRng(Option<StdRng>);

impl FilterRng {
    /// A `StdRng` seeded with `seed`, or the thread-local generator for `None`.
    pub(crate) fn from_seed(seed: Option<u64>) -> Self {
        Self(seed.map(StdRng::seed_from_u64))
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
    Thread(ThreadRng),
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
