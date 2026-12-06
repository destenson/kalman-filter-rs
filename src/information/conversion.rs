//! Conversion utilities between Kalman Filter and Information Filter forms

use crate::prelude::*;

use crate::filter::KalmanFilter;
use crate::information::{InformationFilter, InformationForm, InformationState};
use crate::types::{KalmanError, KalmanResult, KalmanScalar};

/// Convert Kalman Filter to Information Filter
pub fn kalman_to_information<T: KalmanScalar>(
    kf: &KalmanFilter<T>,
) -> KalmanResult<InformationFilter<T>> {
    let n = kf.state_dim;
    let m = kf.measurement_dim;

    debug!(
        "Converting Kalman Filter to Information Filter: state_dim={}, measurement_dim={}",
        n, m
    );

    // Convert state and covariance to information form
    let info_state = InformationState::from_state_covariance(&kf.x, &kf.P)?;
    trace!("KF->IF conversion: information state created");

    InformationFilter::initialize(
        n,
        m,
        info_state.Y,
        info_state.y,
        kf.F.clone(),
        kf.Q.clone(),
        kf.H.clone(),
        kf.R.clone(),
    )
}

/// Convert Information Filter to Kalman Filter
pub fn information_to_kalman<T: KalmanScalar>(
    inf: &InformationFilter<T>,
) -> KalmanResult<KalmanFilter<T>> {
    let n = inf.state_dim;
    let m = inf.measurement_dim;

    debug!(
        "Converting Information Filter to Kalman Filter: state_dim={}, measurement_dim={}",
        n, m
    );

    // Recover state and covariance from information form
    let state = inf.state.recover_state()?;
    let covariance = inf.state.recover_covariance()?;
    trace!("IF->KF conversion: state and covariance recovered");

    KalmanFilter::initialize(
        n,
        m,
        state,
        covariance,
        inf.F.clone(),
        inf.Q.clone(),
        inf.H.clone(),
        inf.R.clone(),
    )
}

/// Hybrid filter that can switch between forms based on sparsity
pub struct HybridFilter<T: KalmanScalar> {
    kf: Option<KalmanFilter<T>>,
    inf: Option<InformationFilter<T>>,
    sparsity_threshold: f64,
    current_form: FilterForm,
}

/// Representation form for hybrid Kalman/Information filter
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FilterForm {
    /// Standard Kalman filter form using covariance matrix P
    Covariance,
    /// Information filter form using information matrix Y = P^-1
    Information,
}

impl<T: KalmanScalar> HybridFilter<T> {
    /// Create new hybrid filter
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        state_dim: usize,
        measurement_dim: usize,
        initial_state: Vec<T>,
        initial_covariance: Vec<T>,
        F: Vec<T>,
        Q: Vec<T>,
        H: Vec<T>,
        R: Vec<T>,
        sparsity_threshold: f64,
    ) -> KalmanResult<Self> {
        debug!(
            "Creating HybridFilter: state_dim={}, measurement_dim={}, sparsity_threshold={:.2}",
            state_dim, measurement_dim, sparsity_threshold
        );
        let kf = KalmanFilter::initialize(
            state_dim,
            measurement_dim,
            initial_state,
            initial_covariance,
            F,
            Q,
            H,
            R,
        )?;

        Ok(Self {
            kf: Some(kf),
            inf: None,
            sparsity_threshold,
            current_form: FilterForm::Covariance,
        })
    }

    /// Switch to information form
    pub fn to_information_form(&mut self) -> KalmanResult<()> {
        if self.current_form == FilterForm::Information {
            trace!("HybridFilter: already in information form");
            return Ok(());
        }

        debug!("HybridFilter: switching from covariance to information form");

        let kf = self
            .kf
            .as_ref()
            .ok_or_else(|| KalmanError::FilterDivergence("No active filter".to_string()))?;
        self.inf = Some(kalman_to_information(kf)?);
        self.kf = None;
        self.current_form = FilterForm::Information;
        debug!("HybridFilter: successfully switched to information form");

        Ok(())
    }

    /// Switch to covariance form
    pub fn to_covariance_form(&mut self) -> KalmanResult<()> {
        if self.current_form == FilterForm::Covariance {
            trace!("HybridFilter: already in covariance form");
            return Ok(());
        }

        debug!("HybridFilter: switching from information to covariance form");

        let inf = self
            .inf
            .as_ref()
            .ok_or_else(|| KalmanError::FilterDivergence("No active filter".to_string()))?;
        self.kf = Some(information_to_kalman(inf)?);
        self.inf = None;
        self.current_form = FilterForm::Covariance;
        debug!("HybridFilter: successfully switched to covariance form");

        Ok(())
    }

    /// Automatically choose form based on measurement sparsity
    pub fn auto_select_form(&mut self, H: &[T]) -> KalmanResult<()> {
        // An empty H has no defined sparsity (0/0), which used to select the
        // covariance form silently.
        if H.is_empty() {
            let (n, m) = match (&self.kf, &self.inf) {
                (Some(kf), _) => (kf.state_dim, kf.measurement_dim),
                (_, Some(inf)) => (inf.state_dim, inf.measurement_dim),
                _ => (0, 0),
            };
            return Err(KalmanError::DimensionMismatch {
                expected: (m, n),
                actual: (0, 0),
            });
        }
        let sparsity = Self::compute_sparsity(H);
        debug!(
            "HybridFilter: auto-selecting form based on sparsity={:.2}% (threshold={:.2}%)",
            sparsity * 100.0,
            self.sparsity_threshold * 100.0
        );

        if sparsity > self.sparsity_threshold {
            debug!("HybridFilter: selecting information form due to high sparsity");
            self.to_information_form()?;
        } else {
            debug!("HybridFilter: selecting covariance form due to low sparsity");
            self.to_covariance_form()?;
        }

        Ok(())
    }

    /// Compute sparsity of a matrix (fraction of zeros)
    fn compute_sparsity(matrix: &[T]) -> f64 {
        let total = matrix.len() as f64;
        let zeros = matrix
            .iter()
            .filter(|&&x| x.abs() < <T as KalmanScalar>::epsilon())
            .count() as f64;
        let sparsity = zeros / total;
        trace!(
            "Matrix sparsity: {:.1}% ({} zeros out of {} elements)",
            sparsity * 100.0,
            zeros as usize,
            matrix.len()
        );
        sparsity
    }

    /// Predict step
    pub fn predict(&mut self) -> KalmanResult<()> {
        debug!("HybridFilter predict: using {:?} form", self.current_form);
        match self.current_form {
            FilterForm::Covariance => {
                if let Some(kf) = &mut self.kf {
                    kf.predict();
                }
            }
            FilterForm::Information => {
                if let Some(inf) = &mut self.inf {
                    inf.predict()?;
                }
            }
        }
        Ok(())
    }

    /// Update step
    pub fn update(&mut self, measurement: &[T]) -> KalmanResult<()> {
        debug!("HybridFilter update: using {:?} form", self.current_form);
        match self.current_form {
            FilterForm::Covariance => {
                if let Some(kf) = &mut self.kf {
                    kf.update(measurement)?;
                }
            }
            FilterForm::Information => {
                if let Some(inf) = &mut self.inf {
                    inf.update(measurement)?;
                }
            }
        }
        Ok(())
    }

    /// Get current state estimate
    pub fn get_state(&self) -> KalmanResult<Vec<T>> {
        match self.current_form {
            FilterForm::Covariance => {
                if let Some(kf) = &self.kf {
                    Ok(kf.x.clone())
                } else {
                    Err(KalmanError::FilterDivergence(
                        "No active filter".to_string(),
                    ))
                }
            }
            FilterForm::Information => {
                if let Some(inf) = &self.inf {
                    inf.get_state()
                } else {
                    Err(KalmanError::FilterDivergence(
                        "No active filter".to_string(),
                    ))
                }
            }
        }
    }

    /// Get current covariance
    pub fn get_covariance(&self) -> KalmanResult<Vec<T>> {
        match self.current_form {
            FilterForm::Covariance => {
                if let Some(kf) = &self.kf {
                    Ok(kf.P.clone())
                } else {
                    Err(KalmanError::FilterDivergence(
                        "No active filter".to_string(),
                    ))
                }
            }
            FilterForm::Information => {
                if let Some(inf) = &self.inf {
                    inf.get_covariance()
                } else {
                    Err(KalmanError::FilterDivergence(
                        "No active filter".to_string(),
                    ))
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_kalman_information_equivalence() {
        // Create identical filters in both forms
        let mut kf = KalmanFilter::<f64>::initialize(
            2,
            1,
            vec![0.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![1.0, 0.1, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![1.0, 0.0],
            vec![0.1],
        )
        .unwrap();

        let mut inf = kalman_to_information(&kf).unwrap();

        // Perform same operations
        kf.predict();
        kf.update(&[1.0]).unwrap();

        inf.predict().unwrap();
        inf.update(&[1.0]).unwrap();

        // Compare states
        let kf_state = kf.state();
        let inf_state = inf.get_state().unwrap();

        for i in 0..2 {
            assert!(
                (kf_state[i] - inf_state[i]).abs() < 1e-10,
                "State mismatch at index {}: KF={}, IF={}",
                i,
                kf_state[i],
                inf_state[i]
            );
        }

        // Compare covariances
        let kf_cov = kf.covariance();
        let inf_cov = inf.get_covariance().unwrap();

        for i in 0..4 {
            assert!(
                (kf_cov[i] - inf_cov[i]).abs() < 1e-10,
                "Covariance mismatch at index {}: KF={}, IF={}",
                i,
                kf_cov[i],
                inf_cov[i]
            );
        }
    }

    fn hybrid() -> HybridFilter<f64> {
        HybridFilter::new(
            2,
            1,
            vec![0.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![1.0, 0.1, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![1.0, 0.0],
            vec![0.1],
            0.5,
        )
        .unwrap()
    }

    #[test]
    fn test_hybrid_switch_without_active_filter_is_an_error() {
        let mut h = hybrid();
        h.kf = None;
        assert!(h.to_information_form().is_err());
        assert_eq!(h.current_form, FilterForm::Covariance);

        let mut h = hybrid();
        h.to_information_form().unwrap();
        h.inf = None;
        assert!(h.to_covariance_form().is_err());
        assert_eq!(h.current_form, FilterForm::Information);
    }

    #[test]
    fn test_hybrid_auto_select_rejects_empty_h() {
        let mut h = hybrid();
        assert!(matches!(
            h.auto_select_form(&[]),
            Err(KalmanError::DimensionMismatch {
                expected: (1, 2),
                actual: (0, 0)
            })
        ));
        assert_eq!(h.current_form, FilterForm::Covariance);
        // A real H still selects by sparsity.
        h.auto_select_form(&[1.0, 0.0, 0.0, 0.0]).unwrap();
        assert_eq!(h.current_form, FilterForm::Information);
    }

    #[test]
    fn test_hybrid_filter() {
        let mut hybrid = HybridFilter::new(
            2,
            1,
            vec![0.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![1.0, 0.1, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![1.0, 0.0],
            vec![0.1],
            0.5, // Switch to IF when >50% sparse
        )
        .unwrap();

        // Start in covariance form
        assert_eq!(hybrid.current_form, FilterForm::Covariance);

        // Switch to information form
        hybrid.to_information_form().unwrap();
        assert_eq!(hybrid.current_form, FilterForm::Information);

        // Perform operations
        hybrid.predict().unwrap();
        hybrid.update(&[1.0]).unwrap();

        let state = hybrid.get_state().unwrap();
        assert!(state[0] > 0.0);
    }
}
