//! A `KalmanFilter` built from a configured `cv::KalmanFilter` tracks it
//! step for step.
#![cfg(feature = "opencv")]

use kalman_filters::opencv::{mat_from_slice, mat_to_vec};
use kalman_filters::{KalmanFilterBuilder, UpdateOptions};
use opencv::core::{Mat, CV_64F};
use opencv::prelude::*;
use opencv::video;

const STEPS: usize = 50;
const TOLERANCE: f64 = 1e-9;

#[test]
fn filter_from_opencv_matches_opencv() {
    // Constant velocity, one axis, dt = 0.5, position measured.
    let mut cv = video::KalmanFilter::new(2, 1, 0, CV_64F).unwrap();
    cv.set_transition_matrix(mat_from_slice(2, 2, &[1.0, 0.5, 0.0, 1.0]).unwrap());
    cv.set_measurement_matrix(mat_from_slice(1, 2, &[1.0, 0.0]).unwrap());
    cv.set_process_noise_cov(mat_from_slice(2, 2, &[1e-2, 0.0, 0.0, 1e-2]).unwrap());
    cv.set_measurement_noise_cov(mat_from_slice(1, 1, &[0.25]).unwrap());
    cv.set_error_cov_post(mat_from_slice(2, 2, &[2.0, 0.0, 0.0, 2.0]).unwrap());
    cv.set_state_post(mat_from_slice(2, 1, &[3.0, -1.0]).unwrap());

    // cv::KalmanFilter updates P as P - K H P.
    let mut ours = KalmanFilterBuilder::<f64>::from_opencv(&cv)
        .unwrap()
        .update_options(UpdateOptions::fast())
        .build()
        .unwrap();

    for step in 0..STEPS {
        let z = [step as f64 * 0.3];
        ours.predict();
        ours.update(&z).unwrap();
        cv.predict(&Mat::default()).unwrap();
        cv.correct(&mat_from_slice(1, 1, &z).unwrap()).unwrap();
    }

    let (_, _, cv_state) = mat_to_vec::<f64>(&cv.state_post()).unwrap();
    let (_, _, cv_cov) = mat_to_vec::<f64>(&cv.error_cov_post()).unwrap();
    for (a, b) in ours.state().iter().zip(&cv_state) {
        assert!((a - b).abs() < TOLERANCE, "state {a} vs OpenCV {b}");
    }
    for (a, b) in ours.covariance().iter().zip(&cv_cov) {
        assert!((a - b).abs() < TOLERANCE, "covariance {a} vs OpenCV {b}");
    }
}
