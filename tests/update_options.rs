//! `UpdateOptions` and `update_with`: the default follows the `stable-update`
//! feature, the simple form agrees with Joseph on a benign model, and turning the PSD check off
//! accepts what the check would reject. A filter built with stored options
//! uses them in plain `update`.

use kalman_filters::filter::KalmanFilter;
use kalman_filters::{
    ExtendedKalmanFilterBuilder, KalmanError, KalmanFilterBuilder, NonlinearSystem, UpdateOptions,
};

fn cv() -> KalmanFilter<f64> {
    KalmanFilter::initialize(
        2,
        1,
        vec![0.0, 1.0],
        vec![1.0, 0.0, 0.0, 1.0],
        vec![1.0, 0.1, 0.0, 1.0],
        vec![0.01, 0.0, 0.0, 0.01],
        vec![1.0, 0.0],
        vec![0.1],
    )
    .unwrap()
}

/// A nearly singular P with R ten orders of magnitude below it: the simple
/// form rounds to an indefinite covariance, the Joseph form does not.
fn ill_conditioned() -> KalmanFilter<f64> {
    let (a, b, c) = (
        1.2349625147290653e7,
        -4.417694986882298e6,
        1.580293238302222e6,
    );
    KalmanFilter::initialize(
        2,
        1,
        vec![0.0, 0.0],
        vec![a, b, b, c],
        vec![1.0, 0.0, 0.0, 1.0],
        vec![0.0; 4],
        vec![1.0, -1.0],
        vec![1.614205426611181e-9],
    )
    .unwrap()
}

fn det2(p: &[f64]) -> f64 {
    p[0] * p[3] - p[1] * p[2]
}

#[test]
fn presets_and_builder_methods_agree() {
    let c = UpdateOptions::checked();
    assert!(c.joseph_form && c.check_psd);
    let f = UpdateOptions::fast();
    assert!(!f.joseph_form && !f.check_psd);
    assert_eq!(c.with_joseph_form(false).with_psd_check(false), f);
    assert_eq!(f.with_joseph_form(true).with_psd_check(true), c);
    assert_eq!(UpdateOptions::default(), UpdateOptions::new());
}

#[cfg(feature = "stable-update")]
#[test]
fn default_options_are_joseph_with_psd_check() {
    assert_eq!(UpdateOptions::default(), UpdateOptions::checked());
    assert_eq!(cv().update_options, UpdateOptions::checked());
}

#[cfg(not(feature = "stable-update"))]
#[test]
fn default_options_are_fast_without_stable_update() {
    assert_eq!(UpdateOptions::default(), UpdateOptions::fast());
    assert_eq!(cv().update_options, UpdateOptions::fast());
}

#[test]
fn update_equals_update_with_default_bit_for_bit() {
    let (mut a, mut b) = (cv(), cv());
    for k in 0..50 {
        a.predict();
        b.predict();
        let z = [(k as f64 * 0.3).sin()];
        a.update(&z).unwrap();
        b.update_with(&z, UpdateOptions::default()).unwrap();
        assert_eq!((&a.x, &a.P), (&b.x, &b.P));
    }
}

#[test]
fn simple_form_matches_joseph_on_a_benign_model() {
    for opts in [
        UpdateOptions::checked().with_joseph_form(false),
        UpdateOptions::fast(),
    ] {
        let (mut j, mut s) = (cv(), cv());
        j.update_options = UpdateOptions::checked();
        for k in 0..100 {
            j.predict();
            s.predict();
            let z = [(k as f64 * 0.3).sin()];
            j.update(&z).unwrap();
            s.update_with(&z, opts).unwrap();
            for (a, b) in j.x.iter().chain(&j.P).zip(s.x.iter().chain(&s.P)) {
                assert!((a - b).abs() <= 1e-12 * (1.0 + a.abs()), "{a} vs {b}");
            }
            assert_eq!(s.P[1], s.P[2], "the simple form keeps P exactly symmetric");
        }
    }
}

#[test]
fn joseph_keeps_the_ill_conditioned_case_psd() {
    let mut kf = ill_conditioned();
    kf.update_options = UpdateOptions::checked();
    kf.update(&[0.0]).unwrap();
    assert!(kf.P[0] >= 0.0 && kf.P[3] >= 0.0);
}

#[test]
fn psd_check_rejects_an_indefinite_simple_update_and_leaves_the_filter_unchanged() {
    let mut kf = ill_conditioned();
    let before = (kf.x.clone(), kf.P.clone());
    let e = kf.update_with(&[0.0], UpdateOptions::checked().with_joseph_form(false));
    assert!(matches!(e, Err(KalmanError::SingularMatrix)), "{e:?}");
    assert_eq!((kf.x.clone(), kf.P.clone()), before);
}

#[test]
fn without_the_psd_check_the_indefinite_result_is_accepted() {
    let mut kf = ill_conditioned();
    kf.update_with(&[0.0], UpdateOptions::fast()).unwrap();
    assert!(
        det2(&kf.P) < 0.0,
        "expected the documented failure mode, got {:?}",
        kf.P
    );
}

#[test]
fn fast_options_still_reject_bad_measurements() {
    let mut kf = cv();
    kf.predict();
    let before = (kf.x.clone(), kf.P.clone());
    // The finiteness check of the measurement runs only with the strict feature.
    if cfg!(feature = "strict") {
        assert!(kf.update_with(&[f64::NAN], UpdateOptions::fast()).is_err());
    }
    assert!(matches!(
        kf.update_with(&[1.0, 2.0], UpdateOptions::fast()),
        Err(KalmanError::DimensionMismatch { .. })
    ));
    assert_eq!((kf.x.clone(), kf.P.clone()), before);
}

fn cv_built(options: Option<UpdateOptions>) -> KalmanFilter<f64> {
    let b = KalmanFilterBuilder::new(2, 1)
        .initial_state(vec![0.0, 1.0])
        .initial_covariance(vec![1.0, 0.0, 0.0, 1.0])
        .transition_matrix(vec![1.0, 0.1, 0.0, 1.0])
        .process_noise(vec![0.01, 0.0, 0.0, 0.01])
        .observation_matrix(vec![1.0, 0.0])
        .measurement_noise(vec![0.1]);
    match options {
        Some(o) => b.update_options(o),
        None => b,
    }
    .build()
    .unwrap()
}

#[test]
fn filters_store_the_default_options_unless_told_otherwise() {
    assert_eq!(cv().update_options, UpdateOptions::default());
    assert_eq!(cv_built(None).update_options, UpdateOptions::default());
    assert_eq!(
        cv_built(Some(UpdateOptions::fast())).update_options,
        UpdateOptions::fast()
    );
}

#[test]
fn update_uses_the_stored_options_and_update_with_overrides_them() {
    let (mut stored, mut per_call, mut joseph) = (
        cv_built(Some(UpdateOptions::fast())),
        cv(),
        cv_built(Some(UpdateOptions::fast())),
    );
    for k in 0..50 {
        let z = [(k as f64 * 0.3).sin()];
        for f in [&mut stored, &mut per_call, &mut joseph] {
            f.predict();
        }
        stored.update(&z).unwrap();
        per_call.update_with(&z, UpdateOptions::fast()).unwrap();
        joseph.update_with(&z, UpdateOptions::checked()).unwrap();
        assert_eq!((&stored.x, &stored.P), (&per_call.x, &per_call.P));
    }
    let mut reference = cv();
    reference.update_options = UpdateOptions::checked();
    for k in 0..50 {
        reference.predict();
        reference.update(&[(k as f64 * 0.3).sin()]).unwrap();
    }
    assert_eq!((&joseph.x, &joseph.P), (&reference.x, &reference.P));
}

#[test]
fn stored_fast_options_accept_the_indefinite_result_unless_checked_per_call() {
    let mut kf = ill_conditioned();
    kf.update_options = UpdateOptions::fast();
    let mut checked = ill_conditioned();
    checked.update_options = UpdateOptions::fast();
    kf.update(&[0.0]).unwrap();
    assert!(det2(&kf.P) < 0.0, "{:?}", kf.P);
    checked
        .update_with(&[0.0], UpdateOptions::checked())
        .unwrap();
    assert!(checked.P[0] >= 0.0 && checked.P[3] >= 0.0);
}

struct Linear;
impl NonlinearSystem<f64> for Linear {
    fn state_transition(&self, x: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        vec![x[0] + dt * x[1], x[1]]
    }
    fn measurement(&self, x: &[f64]) -> Vec<f64> {
        vec![x[0]]
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        vec![1.0, dt, 0.0, 1.0]
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        vec![1.0, 0.0]
    }
    fn state_dim(&self) -> usize {
        2
    }
    fn measurement_dim(&self) -> usize {
        1
    }
}

#[test]
fn ekf_builder_stores_the_options_for_update() {
    let build = |o: UpdateOptions| {
        ExtendedKalmanFilterBuilder::new(Linear)
            .initial_state(vec![0.0, 1.0])
            .initial_covariance(vec![1.0, 0.0, 0.0, 1.0])
            .process_noise(vec![0.01, 0.0, 0.0, 0.01])
            .measurement_noise(vec![0.1])
            .dt(0.1)
            .update_options(o)
            .build()
            .unwrap()
    };
    let (mut stored, mut per_call) = (build(UpdateOptions::fast()), build(UpdateOptions::new()));
    assert_eq!(per_call.update_options, UpdateOptions::default());
    for k in 0..30 {
        let z = [(k as f64 * 0.3).sin()];
        stored.predict();
        per_call.predict();
        stored.update(&z).unwrap();
        per_call.update_with(&z, UpdateOptions::fast()).unwrap();
        assert_eq!((&stored.x, &stored.P), (&per_call.x, &per_call.P));
    }
}

#[cfg(feature = "nalgebra")]
#[test]
fn static_filter_with_update_options_uses_them_in_update() {
    use kalman_filters::nalgebra::{SMatrix, SVector};
    use kalman_filters::StaticKalmanFilter;
    let make = || {
        StaticKalmanFilter::<f64, 1, 2>::new(
            SVector::from([0.0, 1.0]),
            SMatrix::identity(),
            SMatrix::from_row_slice(&[1.0, 0.1, 0.0, 1.0]),
            SMatrix::identity() * 0.01,
            SMatrix::from_row_slice(&[1.0, 0.0]),
            SMatrix::from([[0.1]]),
        )
    };
    assert_eq!(make().update_options, UpdateOptions::default());
    let mut stored = make().with_update_options(UpdateOptions::fast());
    let mut per_call = make();
    for k in 0..30 {
        let z = SVector::from([(k as f64 * 0.3).sin()]);
        stored.predict();
        per_call.predict();
        stored.update(&z).unwrap();
        per_call.update_with(&z, UpdateOptions::fast()).unwrap();
        assert_eq!((stored.x, stored.P), (per_call.x, per_call.P));
    }
}

#[cfg(feature = "nalgebra")]
#[test]
fn static_filter_update_with_matches_the_vec_filter() {
    use kalman_filters::nalgebra::{SMatrix, SVector};
    use kalman_filters::StaticKalmanFilter;
    let mut s = StaticKalmanFilter::<f64, 1, 2>::new(
        SVector::from([0.0, 1.0]),
        SMatrix::identity(),
        SMatrix::from_row_slice(&[1.0, 0.1, 0.0, 1.0]),
        SMatrix::identity() * 0.01,
        SMatrix::from_row_slice(&[1.0, 0.0]),
        SMatrix::from([[0.1]]),
    );
    let mut v = cv();
    for k in 0..30 {
        s.predict();
        v.predict();
        let z = (k as f64 * 0.3).sin();
        s.update_with(&SVector::from([z]), UpdateOptions::fast())
            .unwrap();
        v.update_with(&[z], UpdateOptions::fast()).unwrap();
        for (a, b) in s.state().iter().zip(&v.x) {
            assert!((a - b).abs() <= 1e-12 * (1.0 + a.abs()));
        }
    }
}
