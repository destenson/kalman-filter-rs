//! `KalmanFilter` against OpenCV's `cv::KalmanFilter` (through the `opencv`
//! crate) on the constant-velocity model used in docs/SOTA.md: `axes`
//! independent axes, state `[p0, v0, p1, v1, …]`, positions measured,
//! Q = 1e-3·I, R = 0.1·I, P₀ = I, dt = 0.1, every measurement 1.0, f64.
//! One iteration is one predict and one update.

use criterion::{criterion_group, criterion_main, BenchmarkId, Criterion};
use kalman_filters::filter::KalmanFilter;
use kalman_filters::{KalmanFilterBuilder, UpdateOptions};
use opencv::core::{Mat, CV_64F};
use opencv::prelude::{KalmanFilterTrait, KalmanFilterTraitConst, MatTraitConst, MatTraitConstManual};
use opencv::video;
use std::hint::black_box;

const DT: f64 = 0.1;
const PROCESS_NOISE: f64 = 1e-3;
const MEASUREMENT_NOISE: f64 = 0.1;
const MEASUREMENT: f64 = 1.0;
const STATE_DIMS: [usize; 3] = [4, 12, 32];
/// Steps run on both filters before comparing their states.
const AGREEMENT_STEPS: usize = 200;
const AGREEMENT_TOLERANCE: f64 = 1e-9;

struct Model {
    n: usize,
    m: usize,
    f: Vec<f64>,
    h: Vec<f64>,
    q: Vec<f64>,
    r: Vec<f64>,
    p0: Vec<f64>,
}

fn scaled_identity(size: usize, scale: f64) -> Vec<f64> {
    (0..size * size)
        .map(|i| if i % (size + 1) == 0 { scale } else { 0.0 })
        .collect()
}

fn constant_velocity(n: usize) -> Model {
    let m = n / 2;
    let mut f = scaled_identity(n, 1.0);
    let mut h = vec![0.0; m * n];
    for axis in 0..m {
        let p = 2 * axis;
        f[p * n + p + 1] = DT;
        h[axis * n + p] = 1.0;
    }
    Model {
        n,
        m,
        f,
        h,
        q: scaled_identity(n, PROCESS_NOISE),
        r: scaled_identity(m, MEASUREMENT_NOISE),
        p0: scaled_identity(n, 1.0),
    }
}

fn ours(model: &Model, options: UpdateOptions) -> KalmanFilter<f64> {
    KalmanFilterBuilder::new(model.n, model.m)
        .initial_state(vec![0.0; model.n])
        .initial_covariance(model.p0.clone())
        .transition_matrix(model.f.clone())
        .process_noise(model.q.clone())
        .observation_matrix(model.h.clone())
        .measurement_noise(model.r.clone())
        .update_options(options)
        .build()
        .unwrap()
}

fn mat(rows: usize, cols: usize, data: &[f64]) -> Mat {
    Mat::new_rows_cols_with_data(rows as i32, cols as i32, data)
        .unwrap()
        .try_clone()
        .unwrap()
}

fn opencv_filter(model: &Model) -> video::KalmanFilter {
    let (n, m) = (model.n, model.m);
    let mut kf = video::KalmanFilter::new(n as i32, m as i32, 0, CV_64F).unwrap();
    kf.set_transition_matrix(mat(n, n, &model.f));
    kf.set_measurement_matrix(mat(m, n, &model.h));
    kf.set_process_noise_cov(mat(n, n, &model.q));
    kf.set_measurement_noise_cov(mat(m, m, &model.r));
    kf.set_error_cov_post(mat(n, n, &model.p0));
    kf.set_state_post(mat(n, 1, &vec![0.0; n]));
    kf
}

/// Panics unless both filters end in the same state, so the timings below
/// are known to compare the same computation.
fn assert_agreement(model: &Model) {
    let mut a = ours(model, UpdateOptions::default());
    let mut b = opencv_filter(model);
    let z = vec![MEASUREMENT; model.m];
    let z_mat = mat(model.m, 1, &z);
    for _ in 0..AGREEMENT_STEPS {
        a.predict();
        a.update(&z).unwrap();
        b.predict(&Mat::default()).unwrap();
        b.correct(&z_mat).unwrap();
    }
    let cv_state = b.state_post();
    let cv_state = cv_state.data_typed::<f64>().unwrap();
    for (x, y) in a.state().iter().zip(cv_state) {
        assert!(
            (x - y).abs() < AGREEMENT_TOLERANCE,
            "n = {}: state {x} vs OpenCV {y}",
            model.n
        );
    }
}

fn bench_vs_opencv(c: &mut Criterion) {
    let mut group = c.benchmark_group("opencv_comparison");
    for n in STATE_DIMS {
        let model = constant_velocity(n);
        assert_agreement(&model);
        let z = vec![MEASUREMENT; model.m];
        let z_mat = mat(model.m, 1, &z);
        let no_control = Mat::default();

        let mut checked = ours(&model, UpdateOptions::checked());
        group.bench_with_input(BenchmarkId::new("kalman_filters_checked", n), &n, |b, _| {
            b.iter(|| {
                checked.predict();
                checked.update(black_box(&z)).unwrap();
            })
        });

        let mut fast = ours(&model, UpdateOptions::fast());
        group.bench_with_input(BenchmarkId::new("kalman_filters_fast", n), &n, |b, _| {
            b.iter(|| {
                fast.predict();
                fast.update(black_box(&z)).unwrap();
            })
        });

        let mut cv = opencv_filter(&model);
        group.bench_with_input(BenchmarkId::new("opencv", n), &n, |b, _| {
            b.iter(|| {
                cv.predict(&no_control).unwrap();
                cv.correct(black_box(&z_mat)).unwrap();
            })
        });

        // What a backend would pay: the measurement slice copied into a Mat
        // and the posterior state copied back out on every step.
        let mut cv_conv = opencv_filter(&model);
        let mut out = vec![0.0; n];
        group.bench_with_input(BenchmarkId::new("opencv_with_copies", n), &n, |b, _| {
            b.iter(|| {
                cv_conv.predict(&no_control).unwrap();
                let post = cv_conv.correct(&mat(model.m, 1, black_box(&z))).unwrap();
                out.copy_from_slice(post.data_typed::<f64>().unwrap());
            })
        });
    }
    group.finish();
}

criterion_group!(benches, bench_vs_opencv);
criterion_main!(benches);
