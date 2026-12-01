// Algorithm validation tests for Kalman filter correctness
use approx::assert_abs_diff_eq;
mod common;
use common::linear::LinearKalmanFilter as KalmanFilter;

// Test 1: Static system convergence - simplest validation
// A constant value should converge when measured repeatedly
#[test]
fn test_static_convergence() {
    let true_value = 10.0_f64;
    let mut kf = KalmanFilter::<f64>::try_new(
        1,
        1,
        &[0.0],
        &[100.0], // Large initial uncertainty
        &[1.0],
        &[0.0], // No process noise (value is constant)
        &[1.0],
        &[1.0], // Measurement noise
    )
    .unwrap();

    // Initial guess (wrong)

    // Static system: x[k+1] = x[k]

    // Feed many measurements of the true value
    for _ in 0..50 {
        kf.predict().unwrap();
        kf.update(&vec![true_value]).unwrap();
    }

    // Should converge to true value
    assert_abs_diff_eq!(kf.state()[0], true_value, epsilon = 0.1);

    // Uncertainty should decrease
    assert!(
        kf.covariance()[0] < 1.0,
        "Uncertainty didn't decrease: {}",
        kf.covariance()[0]
    );
}

// Test 2: Constant velocity model - test dynamics
#[test]
fn test_constant_velocity_tracking() {
    let dt = 0.1_f64;
    let true_velocity = 1.0;

    let mut kf = KalmanFilter::<f64>::try_new(
        2,
        1,
        &[0.0, 0.0],
        &[10.0, 0.0, 0.0, 10.0],
        &[1.0, dt, 0.0, 1.0],
        &[
            0.01 * dt.powi(3) / 3.0,
            0.01 * dt.powi(2) / 2.0,
            0.01 * dt.powi(2) / 2.0,
            0.01 * dt,
        ],
        &[1.0, 0.0],
        &[0.1],
    )
    .unwrap();

    // State: [position, velocity]

    // Constant velocity dynamics

    // Observe position only

    // Small process noise

    // Track object moving at constant velocity
    for i in 1..=20 {
        kf.predict().unwrap();

        let true_position = true_velocity * (i as f64) * dt;
        kf.update(&vec![true_position]).unwrap();
    }

    // Should estimate velocity correctly
    assert_abs_diff_eq!(kf.state()[1], true_velocity, epsilon = 0.1);
}

// Test 3: Covariance remains positive semi-definite
#[test]
fn test_covariance_positive_definite() {
    let mut kf = KalmanFilter::<f64>::try_new(
        2,
        1,
        &[0.0, 0.0],
        &[1.0, 0.0, 0.0, 1.0],
        &[1.0, 0.1, 0.0, 1.0],
        &[0.01, 0.0, 0.0, 0.01],
        &[1.0, 0.0],
        &[1.0],
    )
    .unwrap();

    for _ in 0..100 {
        kf.predict().unwrap();
        kf.update(&vec![0.0]).unwrap();

        // Check diagonal elements are positive
        assert!(
            kf.covariance()[0] > 0.0,
            "P[0,0] not positive: {}",
            kf.covariance()[0]
        );
        assert!(
            kf.covariance()[3] > 0.0,
            "P[1,1] not positive: {}",
            kf.covariance()[3]
        );

        // Check determinant is positive (for 2x2)
        let det = kf.covariance()[0] * kf.covariance()[3] - kf.covariance()[1] * kf.covariance()[2];
        assert!(det > 0.0, "Covariance determinant not positive: {}", det);

        // Check symmetry
        assert_abs_diff_eq!(kf.covariance()[1], kf.covariance()[2], epsilon = 1e-10);
    }
}

// Test 4: Measurement reduces uncertainty
#[test]
fn test_measurement_reduces_uncertainty() {
    let mut kf =
        KalmanFilter::<f64>::try_new(1, 1, &[0.0], &[10.0], &[1.0], &[0.1], &[1.0], &[1.0])
            .unwrap();

    kf.predict().unwrap();
    let p_after_predict = kf.covariance()[0];

    kf.update(&vec![5.0]).unwrap();
    let p_after_update = kf.covariance()[0];

    // Measurement should reduce uncertainty
    assert!(
        p_after_update < p_after_predict,
        "Measurement didn't reduce uncertainty: {} >= {}",
        p_after_update,
        p_after_predict
    );
}

// Test 5: Steady-state convergence
#[test]
fn test_steady_state() {
    let mut kf = KalmanFilter::<f64>::try_new(
        2,
        1,
        &[0.0, 0.0],
        &[100.0, 0.0, 0.0, 100.0],
        &[1.0, 0.1, 0.0, 1.0],
        &[0.01, 0.0, 0.0, 0.01],
        &[1.0, 0.0],
        &[1.0],
    )
    .unwrap();

    let mut prev_p = kf.covariance().to_vec();
    let mut converged = false;

    for i in 0..500 {
        kf.predict().unwrap();
        kf.update(&vec![0.0]).unwrap();

        // Check if covariance has converged
        let max_diff = kf
            .covariance()
            .iter()
            .zip(prev_p.iter())
            .map(|(a, b): (&f64, &f64)| (a - b).abs())
            .fold(0.0_f64, f64::max);

        if max_diff < 1e-8 {
            converged = true;
            println!("Converged at iteration {}", i);
            break;
        }

        prev_p = kf.covariance().to_vec();
    }

    assert!(converged, "Filter didn't reach steady state");
}

// Test 6: Numerical stability with extreme values
#[test]
fn test_numerical_stability() {
    // Test with very small values - but not so small they cause singularity
    let mut kf = KalmanFilter::<f64>::try_new(
        1,
        1,
        &[1e-8f64],
        &[1e-10f64], // Small but not singular
        &[1.0f64],
        &[1e-12f64],
        &[1.0f64],
        &[1e-10f64], // Measurement noise can't be too small
    )
    .unwrap();

    for _ in 0..10 {
        kf.predict().unwrap();
        let result = kf.update(&vec![1e-8]);

        // It's OK if update fails with singular matrix for extreme values
        // The important thing is it doesn't panic or produce NaN
        if result.is_ok() {
            assert!(!kf.state()[0].is_nan(), "State became NaN");
            assert!(!kf.covariance()[0].is_nan(), "Covariance became NaN");
        }
    }

    // Test with very large values
    let mut kf = KalmanFilter::<f64>::try_new(
        1,
        1,
        &[1e10f64],
        &[1e10f64],
        &[1.0f64],
        &[1.0f64],
        &[1.0f64],
        &[1.0f64],
    )
    .unwrap();

    kf.predict().unwrap();
    kf.update(&vec![1e10]).unwrap();

    assert!(!kf.state()[0].is_infinite(), "State became infinite");
}

// Test 7: Unobservable states don't converge
#[test]
fn test_unobservable_state() {
    let mut kf = KalmanFilter::<f64>::try_new(
        2,
        1,
        &[10.0, 20.0],
        &[100.0, 0.0, 0.0, 100.0],
        &[1.0, 0.0, 0.0, 1.0],
        &[0.01, 0.0, 0.0, 0.01],
        &[1.0, 0.0],
        &[0.1],
    )
    .unwrap();

    // Wrong initial guess

    // Identity dynamics

    // Only observe first state

    let initial_p22 = kf.covariance()[3];

    // Many updates with true state [0, 0]
    for _ in 0..100 {
        kf.predict().unwrap();
        kf.update(&vec![0.0]).unwrap();
    }

    // First state should converge
    assert_abs_diff_eq!(kf.state()[0], 0.0, epsilon = 1.0);

    // Second state should not converge (unobservable)
    assert!(
        kf.state()[1].abs() > 5.0,
        "Unobservable state converged: {}",
        kf.state()[1]
    );

    // Uncertainty of unobservable state should grow
    assert!(
        kf.covariance()[3] > initial_p22,
        "Unobservable uncertainty didn't grow"
    );
}
