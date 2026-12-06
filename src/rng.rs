//! Random number sources of the particle and ensemble filters.

use crate::prelude::*;
use rand::rngs::{StdRng, ThreadRng};
use rand::{thread_rng, RngCore, SeedableRng};

#[cfg(feature = "chacha")]
use rand_chacha::ChaCha8Rng;

/// Where a [`ParticleFilter`](crate::ParticleFilter) or
/// [`EnsembleKalmanFilter`](crate::EnsembleKalmanFilter) draws its random
/// numbers.
///
/// The default, [`FilterRng::default`], is unseeded: every draw comes from
/// `rand::thread_rng`, so each run differs. A filter built with the
/// builders' `seed(u64)` holds a `StdRng` seeded from that value, and with
/// the `chacha` feature, `seed_chacha(u64)` holds a `ChaCha8Rng` instead.
/// A seeded filter makes the same draws, and so gives the same results, on
/// every run with the same inputs, in its serial and `_par` methods alike
/// and whatever the number of threads.
///
/// `StdRng`'s algorithm may change in a future `rand` release, which would
/// change the draws of a `seed`. A `seed_chacha` seed keeps its draws.
#[derive(Clone, Debug, Default)]
pub struct FilterRng(Source);

#[derive(Clone, Debug, Default)]
enum Source {
    #[default]
    Thread,
    Std(Box<StdRng>),
    #[cfg(feature = "chacha")]
    ChaCha(Box<ChaCha8Rng>),
}

/// The number of particles that share one random number generator in a
/// seeded filter's predict step. Fixed, so the draws do not depend on the
/// number of threads.
pub(crate) const CHUNK: usize = 256;

impl FilterRng {
    /// A `StdRng` seeded from `seed`.
    pub(crate) fn seeded(seed: u64) -> Self {
        Self(Source::Std(Box::new(StdRng::seed_from_u64(seed))))
    }

    /// A `ChaCha8Rng` seeded from `seed`.
    #[cfg(feature = "chacha")]
    pub(crate) fn seeded_chacha(seed: u64) -> Self {
        Self(Source::ChaCha(Box::new(ChaCha8Rng::seed_from_u64(seed))))
    }

    /// The generator for one serial step: `thread_rng` when unseeded,
    /// otherwise a generator seeded from the next draw of the filter's own.
    pub(crate) fn step(&mut self) -> StepRng {
        match &mut self.0 {
            Source::Thread => StepRng::Thread(thread_rng()),
            Source::Std(rng) => StepRng::Std(StdRng::seed_from_u64(rng.next_u64())),
            #[cfg(feature = "chacha")]
            Source::ChaCha(rng) => StepRng::ChaCha(ChaCha8Rng::seed_from_u64(rng.next_u64())),
        }
    }

    /// The generators for one step split into chunks of [`CHUNK`] items,
    /// or `None` when unseeded.
    pub(crate) fn chunks(&mut self) -> Option<ChunkRngs> {
        let (key, chacha) = match &mut self.0 {
            Source::Thread => return None,
            Source::Std(rng) => (rng.next_u64(), false),
            #[cfg(feature = "chacha")]
            Source::ChaCha(rng) => (rng.next_u64(), true),
        };
        Some(ChunkRngs { key, chacha })
    }
}

/// The per-chunk generators of one seeded step (see [`FilterRng::chunks`]).
#[derive(Clone, Copy)]
pub(crate) struct ChunkRngs {
    key: u64,
    chacha: bool,
}

impl ChunkRngs {
    /// The generator of chunk `index`.
    pub(crate) fn rng(&self, index: usize) -> StepRng {
        let seed = self
            .key
            .wrapping_add((index as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        #[cfg(feature = "chacha")]
        if self.chacha {
            return StepRng::ChaCha(ChaCha8Rng::seed_from_u64(seed));
        }
        StepRng::Std(StdRng::seed_from_u64(seed))
    }
}

/// The generator a step draws from. A short-lived local, so the seeded
/// variants are not boxed: that would allocate once per step or chunk.
#[allow(clippy::large_enum_variant)]
pub(crate) enum StepRng {
    Thread(ThreadRng),
    Std(StdRng),
    #[cfg(feature = "chacha")]
    ChaCha(ChaCha8Rng),
}

impl RngCore for StepRng {
    fn next_u32(&mut self) -> u32 {
        match self {
            Self::Thread(r) => r.next_u32(),
            Self::Std(r) => r.next_u32(),
            #[cfg(feature = "chacha")]
            Self::ChaCha(r) => r.next_u32(),
        }
    }

    fn next_u64(&mut self) -> u64 {
        match self {
            Self::Thread(r) => r.next_u64(),
            Self::Std(r) => r.next_u64(),
            #[cfg(feature = "chacha")]
            Self::ChaCha(r) => r.next_u64(),
        }
    }

    fn fill_bytes(&mut self, dest: &mut [u8]) {
        match self {
            Self::Thread(r) => r.fill_bytes(dest),
            Self::Std(r) => r.fill_bytes(dest),
            #[cfg(feature = "chacha")]
            Self::ChaCha(r) => r.fill_bytes(dest),
        }
    }

    fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), rand::Error> {
        match self {
            Self::Thread(r) => r.try_fill_bytes(dest),
            Self::Std(r) => r.try_fill_bytes(dest),
            #[cfg(feature = "chacha")]
            Self::ChaCha(r) => r.try_fill_bytes(dest),
        }
    }
}
