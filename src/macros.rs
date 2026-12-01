//! Crate-internal logging macros.
//!
//! With the `log` feature (on by default) these forward to the `log` crate.
//! Without it they expand to nothing, so the crate builds without `log` and
//! the arguments are never evaluated, the same as a disabled `log` level.

#[cfg(feature = "log")]
macro_rules! error {
    ($($t:tt)*) => {
        ::log::error!($($t)*)
    };
}
#[cfg(not(feature = "log"))]
macro_rules! error {
    ($($t:tt)*) => {
        ()
    };
}

#[cfg(feature = "log")]
macro_rules! warn {
    ($($t:tt)*) => {
        ::log::warn!($($t)*)
    };
}
#[cfg(not(feature = "log"))]
macro_rules! warn {
    ($($t:tt)*) => {
        ()
    };
}

#[cfg(feature = "log")]
macro_rules! info {
    ($($t:tt)*) => {
        ::log::info!($($t)*)
    };
}
#[cfg(not(feature = "log"))]
macro_rules! info {
    ($($t:tt)*) => {
        ()
    };
}

#[cfg(feature = "log")]
macro_rules! debug {
    ($($t:tt)*) => {
        ::log::debug!($($t)*)
    };
}
#[cfg(not(feature = "log"))]
macro_rules! debug {
    ($($t:tt)*) => {
        ()
    };
}

#[cfg(feature = "log")]
macro_rules! trace {
    ($($t:tt)*) => {
        ::log::trace!($($t)*)
    };
}
#[cfg(not(feature = "log"))]
macro_rules! trace {
    ($($t:tt)*) => {
        ()
    };
}

/// `log_enabled!(Trace)`: whether that level is enabled. Always `false`
/// without the `log` feature.
#[cfg(feature = "log")]
macro_rules! log_enabled {
    ($level:ident) => {
        ::log::log_enabled!(::log::Level::$level)
    };
}
#[cfg(not(feature = "log"))]
macro_rules! log_enabled {
    ($level:ident) => {
        false
    };
}
