//! Crate-internal logging macros.
//!
//! With the `log` feature (on by default) these forward to the `log` crate.
//! Without it they expand to nothing, so the crate builds without `log` and
//! the arguments are never evaluated, the same as a disabled `log` level.

macro_rules! define_log_macro {
    ($d:tt $name:ident) => {
        #[cfg(feature = "log")]
        macro_rules! $name {
                    ($d($d t:tt)*) => {
                        ::log::$name!($d($d t)*)
                    };
                }
        #[cfg(not(feature = "log"))]
        macro_rules! $name {
            ($d($d t:tt)*) => {
                ()
            };
        }
    };
}

define_log_macro!($ error);
define_log_macro!($ warn);
define_log_macro!($ info);
define_log_macro!($ debug);
define_log_macro!($ trace);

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
