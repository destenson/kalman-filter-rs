//! `UpdateOptions` and `update_with`: the default is unchanged, the simple
//! form agrees with Joseph on a benign model, and turning the PSD check off
//! accepts what the check would reject.

use kalman_filters::filter::KalmanFilter;
use kalman_filters::{KalmanError, UpdateOptions};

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
fn default_options_are_joseph_with_psd_check() {
    let o = UpdateOptions::default();
    assert!(o.joseph_form && o.check_psd);
    assert_eq!(o, UpdateOptions::new());
    let f = UpdateOptions::fast();
    assert!(!f.joseph_form && !f.check_psd);
    assert_eq!(
        UpdateOptions::new()
            .with_joseph_form(false)
            .with_psd_check(false),
        f
    );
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
        UpdateOptions::new().with_joseph_form(false),
        UpdateOptions::fast(),
    ] {
        let (mut j, mut s) = (cv(), cv());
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
    kf.update(&[0.0]).unwrap();
    assert!(kf.P[0] >= 0.0 && kf.P[3] >= 0.0);
}

#[test]
fn psd_check_rejects_an_indefinite_simple_update_and_leaves_the_filter_unchanged() {
    let mut kf = ill_conditioned();
    let before = (kf.x.clone(), kf.P.clone());
    let e = kf.update_with(&[0.0], UpdateOptions::new().with_joseph_form(false));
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
    assert!(kf.update_with(&[f64::NAN], UpdateOptions::fast()).is_err());
    assert!(matches!(
        kf.update_with(&[1.0, 2.0], UpdateOptions::fast()),
        Err(KalmanError::DimensionMismatch { .. })
    ));
    assert_eq!((kf.x.clone(), kf.P.clone()), before);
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
