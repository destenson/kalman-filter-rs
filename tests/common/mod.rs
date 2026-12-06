//! Adapter that gives the 1.x `KalmanFilter` the constructor and method
//! shape of the 2.0 `LinearKalmanFilter`, so tests written for the 2.0 line
//! can run unchanged against 1.x. Every call forwards to
//! `kalman_filters::filter::KalmanFilter`. The filter is built with
//! `UpdateOptions::checked()`, the update the 2.0 tests assume, so the tests
//! give the same results whether or not the `stable-update` feature is on.
#![allow(dead_code)]

pub mod linear {
    use kalman_filters::filter::KalmanFilter;
    use kalman_filters::{KalmanResult, KalmanScalar};

    pub struct LinearKalmanFilter<T: KalmanScalar> {
        inner: KalmanFilter<T>,
    }

    impl<T: KalmanScalar> LinearKalmanFilter<T> {
        #[allow(clippy::too_many_arguments)]
        pub fn try_new(
            state_dim: usize,
            measurement_dim: usize,
            x0: &[T],
            p0: &[T],
            f: &[T],
            q: &[T],
            h: &[T],
            r: &[T],
        ) -> KalmanResult<Self> {
            KalmanFilter::initialize(
                state_dim,
                measurement_dim,
                x0.to_vec(),
                p0.to_vec(),
                f.to_vec(),
                q.to_vec(),
                h.to_vec(),
                r.to_vec(),
            )
            .map(|mut inner| {
                inner.update_options = kalman_filters::UpdateOptions::checked();
                Self { inner }
            })
        }

        /// The wrapped 1.x filter, for 1.x APIs that take `&KalmanFilter`.
        pub fn inner(&self) -> &KalmanFilter<T> {
            &self.inner
        }

        pub fn state_dim(&self) -> usize {
            self.inner.state_dim
        }

        pub fn measurement_dim(&self) -> usize {
            self.inner.measurement_dim
        }

        pub fn state(&self) -> &[T] {
            self.inner.state()
        }

        pub fn covariance(&self) -> &[T] {
            self.inner.covariance()
        }

        /// 1.x `predict` cannot fail, so this always returns `Ok`.
        pub fn predict(&mut self) -> KalmanResult<()> {
            self.inner.predict();
            Ok(())
        }

        pub fn update(&mut self, z: &[T]) -> KalmanResult<()> {
            self.inner.update(z)
        }
    }
}
