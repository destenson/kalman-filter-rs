//! The buffer-writing model methods of `NonlinearSystem` (`*_into`): a model
//! that implements them gives the same results as one that implements only the
//! `Vec` methods, and lets the extended filter run without allocating.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use kalman_filters::{ExtendedKalmanFilterBuilder, NonlinearSystem, UnscentedKalmanFilterBuilder};

struct Counting;

thread_local! {
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCS.with(|c| c.set(c.get() + 1));
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn allocs() -> usize {
    ALLOCS.with(|c| c.get())
}

const DT: f64 = 0.1;

/// Constant velocity in two axes with a range-like nonlinear measurement.
/// `INTO` selects whether the `*_into` methods are overridden.
struct Cv<const INTO: bool>;

impl<const INTO: bool> NonlinearSystem<f64> for Cv<INTO> {
    fn state_transition(&self, x: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        let mut out = vec![0.0; 4];
        transition(x, dt, &mut out);
        out
    }
    fn measurement(&self, x: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; 2];
        measure(x, &mut out);
        out
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        let mut out = vec![0.0; 16];
        transition_jacobian(dt, &mut out);
        out
    }
    fn measurement_jacobian(&self, x: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; 8];
        measure_jacobian(x, &mut out);
        out
    }
    fn state_transition_into(&self, x: &[f64], c: Option<&[f64]>, dt: f64, out: &mut [f64]) {
        if INTO {
            transition(x, dt, out)
        } else {
            out.copy_from_slice(&self.state_transition(x, c, dt))
        }
    }
    fn measurement_into(&self, x: &[f64], out: &mut [f64]) {
        if INTO {
            measure(x, out)
        } else {
            out.copy_from_slice(&self.measurement(x))
        }
    }
    fn state_jacobian_into(&self, x: &[f64], c: Option<&[f64]>, dt: f64, out: &mut [f64]) {
        if INTO {
            transition_jacobian(dt, out)
        } else {
            out.copy_from_slice(&self.state_jacobian(x, c, dt))
        }
    }
    fn measurement_jacobian_into(&self, x: &[f64], out: &mut [f64]) {
        if INTO {
            measure_jacobian(x, out)
        } else {
            out.copy_from_slice(&self.measurement_jacobian(x))
        }
    }
    fn state_dim(&self) -> usize {
        4
    }
    fn measurement_dim(&self) -> usize {
        2
    }
}

/// The same model relying on the default `*_into` methods.
struct CvDefault;

impl NonlinearSystem<f64> for CvDefault {
    fn state_transition(&self, x: &[f64], c: Option<&[f64]>, dt: f64) -> Vec<f64> {
        Cv::<false>.state_transition(x, c, dt)
    }
    fn measurement(&self, x: &[f64]) -> Vec<f64> {
        Cv::<false>.measurement(x)
    }
    fn state_jacobian(&self, x: &[f64], c: Option<&[f64]>, dt: f64) -> Vec<f64> {
        Cv::<false>.state_jacobian(x, c, dt)
    }
    fn measurement_jacobian(&self, x: &[f64]) -> Vec<f64> {
        Cv::<false>.measurement_jacobian(x)
    }
    fn state_dim(&self) -> usize {
        4
    }
    fn measurement_dim(&self) -> usize {
        2
    }
}

fn transition(x: &[f64], dt: f64, out: &mut [f64]) {
    out.copy_from_slice(&x[..4]);
    out[0] += dt * x[1];
    out[2] += dt * x[3];
}

fn transition_jacobian(dt: f64, out: &mut [f64]) {
    out.fill(0.0);
    for i in 0..4 {
        out[i * 4 + i] = 1.0;
    }
    out[1] = dt;
    out[2 * 4 + 3] = dt;
}

fn measure(x: &[f64], out: &mut [f64]) {
    out[0] = (x[0] * x[0] + x[2] * x[2]).sqrt();
    out[1] = x[0] + 0.1 * x[2];
}

fn measure_jacobian(x: &[f64], out: &mut [f64]) {
    let r = (x[0] * x[0] + x[2] * x[2]).sqrt();
    out.fill(0.0);
    out[0] = x[0] / r;
    out[2] = x[2] / r;
    out[4] = 1.0;
    out[6] = 0.1;
}

fn eye(k: usize, s: f64) -> Vec<f64> {
    let mut a = vec![0.0; k * k];
    for i in 0..k {
        a[i * k + i] = s;
    }
    a
}

fn z(k: usize) -> [f64; 2] {
    let t = k as f64 * DT;
    [10.0 + t, 10.0 + 0.5 * t]
}

fn ekf<S: NonlinearSystem<f64>>(system: S) -> kalman_filters::ExtendedKalmanFilter<f64, S> {
    ExtendedKalmanFilterBuilder::new(system)
        .initial_state(vec![10.0, 1.0, 1.0, 0.0])
        .initial_covariance(eye(4, 1.0))
        .process_noise(eye(4, 1e-3))
        .measurement_noise(eye(2, 0.1))
        .dt(DT)
        .build()
        .unwrap()
}

fn bits(a: &[f64]) -> Vec<u64> {
    a.iter().map(|v| v.to_bits()).collect()
}

#[test]
fn ekf_into_methods_give_the_same_results() {
    let (mut a, mut b, mut c) = (ekf(Cv::<true>), ekf(Cv::<false>), ekf(CvDefault));
    for k in 0..50 {
        for f in [&mut a as &mut dyn Step, &mut b, &mut c] {
            f.step(&z(k));
        }
    }
    assert_eq!(bits(&a.x), bits(&b.x));
    assert_eq!(bits(&a.P), bits(&b.P));
    assert_eq!(bits(&a.x), bits(&c.x));
    assert_eq!(bits(&a.P), bits(&c.P));
}

trait Step {
    fn step(&mut self, z: &[f64]);
}

impl<S: NonlinearSystem<f64>> Step for kalman_filters::ExtendedKalmanFilter<f64, S> {
    fn step(&mut self, z: &[f64]) {
        self.predict();
        self.update(z).unwrap();
    }
}

#[test]
fn ekf_with_into_methods_does_not_allocate_in_steady_state() {
    let mut f = ekf(Cv::<true>);
    f.step(&z(0));
    let before = allocs();
    for k in 1..100 {
        f.step(&z(k));
    }
    assert_eq!(allocs() - before, 0, "allocations in 99 EKF cycles");
}

fn ukf_run<S: NonlinearSystem<f64>>(system: S) -> (Vec<f64>, Vec<f64>) {
    let mut f = UnscentedKalmanFilterBuilder::new(system)
        .initial_state(vec![10.0, 1.0, 1.0, 0.0])
        .initial_covariance(eye(4, 1.0))
        .process_noise(eye(4, 1e-3))
        .measurement_noise(eye(2, 0.1))
        .dt(DT)
        .build()
        .unwrap();
    for k in 0..50 {
        f.predict().unwrap();
        f.update(&z(k)).unwrap();
    }
    (f.x.clone(), f.P.clone())
}

#[test]
fn ukf_into_methods_give_the_same_results() {
    let (a, b) = (ukf_run(Cv::<true>), ukf_run(CvDefault));
    assert_eq!(bits(&a.0), bits(&b.0));
    assert_eq!(bits(&a.1), bits(&b.1));
}
