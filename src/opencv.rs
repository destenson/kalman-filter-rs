//! Conversions between OpenCV `Mat`s and this crate's row-major `Vec<T>`
//! matrices, and construction of a [`KalmanFilterBuilder`] from a configured
//! `cv::KalmanFilter`.
//!
//! Errors are reported as `opencv::Error`, so a caller already handling
//! OpenCV results needs no second error type.

use crate::builder::KalmanFilterBuilder;
use crate::types::KalmanScalar;
use ::opencv::core::{self, Mat, StsBadArg};
use ::opencv::prelude::*;
use ::opencv::video;
use ::opencv::{Error, Result};

/// Copies a row-major `rows × cols` slice into a new owned `Mat` whose
/// element type matches `T` (`CV_32F` for `f32`, `CV_64F` for `f64`).
pub fn mat_from_slice<T: DataType>(rows: usize, cols: usize, data: &[T]) -> Result<Mat> {
    if rows.checked_mul(cols) != Some(data.len()) {
        return Err(bad_arg(&format!(
            "{rows}x{cols} Mat needs {} elements, got {}",
            rows.saturating_mul(cols),
            data.len()
        )));
    }
    let rows = i32::try_from(rows).map_err(|_| bad_arg("rows does not fit in i32"))?;
    // from_slice + reshape is used instead of new_rows_cols_with_data because
    // its signature is the same across the whole supported opencv range.
    Mat::from_slice(data)?.reshape(1, rows)?.try_clone()
}

/// Copies a two-dimensional `Mat` into `(rows, cols, row-major data)`.
/// Fails if the `Mat`'s element type is not `T` or its data is not
/// continuous (for example a column view of a larger `Mat`).
pub fn mat_to_vec<T: DataType>(mat: &impl MatTraitConst) -> Result<(usize, usize, Vec<T>)> {
    if mat.dims() != 2 {
        return Err(bad_arg(&format!(
            "expected a 2-dimensional Mat, got {} dimensions",
            mat.dims()
        )));
    }
    let data = mat.data_typed::<T>()?.to_vec();
    // dims() == 2 guarantees non-negative rows and cols.
    Ok((mat.rows() as usize, mat.cols() as usize, data))
}

impl<T> KalmanFilterBuilder<T>
where
    T: KalmanScalar + DataType,
{
    /// A builder holding copies of `kf`'s `statePost`, `errorCovPost`,
    /// `transitionMatrix`, `processNoiseCov`, `measurementMatrix` and
    /// `measurementNoiseCov`. The dimensions come from `statePost` and
    /// `measurementMatrix`; [`build`](Self::build) validates the rest.
    ///
    /// Fails if `kf` has a control matrix, because [`KalmanFilter`](crate::filter::KalmanFilter)
    /// has no control input, or if `kf`'s element type is not `T`.
    pub fn from_opencv(kf: &impl video::KalmanFilterTraitConst) -> Result<Self> {
        if !kf.control_matrix().empty() {
            return Err(bad_arg(
                "cv::KalmanFilter has a control matrix; KalmanFilter has no control input",
            ));
        }
        let (state_dim, _, state) = mat_to_vec::<T>(&kf.state_post())?;
        let (measurement_dim, _, observation) = mat_to_vec::<T>(&kf.measurement_matrix())?;
        let matrix = |m: Mat| mat_to_vec::<T>(&m).map(|(_, _, data)| data);
        Ok(Self::new(state_dim, measurement_dim)
            .initial_state(state)
            .initial_covariance(matrix(kf.error_cov_post())?)
            .transition_matrix(matrix(kf.transition_matrix())?)
            .process_noise(matrix(kf.process_noise_cov())?)
            .observation_matrix(observation)
            .measurement_noise(matrix(kf.measurement_noise_cov())?))
    }
}

fn bad_arg(message: &str) -> Error {
    Error::new(StsBadArg, message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use opencv::core::{CV_32F, CV_64F};

    #[test]
    fn slice_mat_round_trip() {
        let data = [1.0_f64, 2.0, 3.0, 4.0, 5.0, 6.0];
        let mat = mat_from_slice(2, 3, &data).unwrap();
        assert_eq!((mat.rows(), mat.cols(), mat.typ()), (2, 3, CV_64F));
        assert_eq!(mat_to_vec::<f64>(&mat).unwrap(), (2, 3, data.to_vec()));
    }

    #[test]
    fn mat_from_slice_rejects_wrong_length() {
        assert!(mat_from_slice(2, 2, &[1.0_f64, 2.0, 3.0]).is_err());
    }

    #[test]
    fn mat_to_vec_rejects_wrong_element_type() {
        let mat = mat_from_slice(1, 2, &[1.0_f32, 2.0]).unwrap();
        assert_eq!(mat.typ(), CV_32F);
        assert!(mat_to_vec::<f64>(&mat).is_err());
    }

    #[test]
    fn mat_to_vec_rejects_non_continuous_view() {
        let mat = mat_from_slice(2, 2, &[1.0_f64, 2.0, 3.0, 4.0]).unwrap();
        let column = mat.col(0).unwrap();
        assert!(mat_to_vec::<f64>(&column).is_err());
    }

    #[test]
    fn from_opencv_rejects_control_matrix() {
        let kf = video::KalmanFilter::new(2, 1, 1, CV_64F).unwrap();
        assert!(KalmanFilterBuilder::<f64>::from_opencv(&kf).is_err());
    }

    #[test]
    fn from_opencv_rejects_wrong_element_type() {
        let kf = video::KalmanFilter::new(2, 1, 0, CV_32F).unwrap();
        assert!(KalmanFilterBuilder::<f64>::from_opencv(&kf).is_err());
    }
}
