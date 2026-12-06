//! Settings for the `_par` methods of the `parallel` feature.

use std::sync::OnceLock;
use std::time::{Duration, Instant};

/// When the `_par` methods of a filter use rayon's thread pool.
///
/// Each filter that has `_par` methods keeps one of these in its
/// `parallel_tuning` field, and times every run of each `_par` step on that
/// filter. A step runs on the calling thread unless its serial time is
/// longer than [`Self::budget`] and its last parallel run was faster than
/// its last serial run. Small particle sets, ensembles and cheap models
/// therefore stay serial, as do steps that are slower in parallel for other
/// reasons (such as contention for memory), and the thread pool is only used
/// where it pays off. With a thread pool of one thread, `_par` steps always
/// run serially.
///
/// The first call of each `_par` step runs serially. Once its serial time is
/// over the budget, the next call runs in parallel to time that. Every 64th
/// call after that runs serially, and the call after it in parallel, to
/// measure both again, so the choice follows changes in the model's cost.
///
/// Unless a budget is set with [`Self::new`] or [`Self::set_budget`], the
/// budget is [`Self::default_budget`], derived from the cost of handing work
/// to the thread pool, measured once per process.
#[derive(Debug, Clone, Default)]
pub struct ParallelTuning {
    budget: Option<Duration>,
    steps: [StepTiming; 3],
}

/// The timing kept for one kind of step (for example predict or update).
#[derive(Debug, Clone, Copy, Default)]
struct StepTiming {
    /// Calls since both times were last measured.
    calls: u32,
    /// The step's last serial time.
    serial: Option<Duration>,
    /// The step's last parallel time, if it has been measured since the last
    /// re-measurement.
    parallel: Option<Duration>,
}

/// How a `_par` step runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Plan {
    /// Serially, timing the run.
    Serial,
    /// On the thread pool.
    Parallel,
}

/// A `_par` step whose timing is kept separately.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Step {
    /// Predict, or the ensemble filter's forecast.
    Predict = 0,
    /// Update.
    Update = 1,
    /// The particle filter's Gaussian update or the ensemble filter's
    /// localized update.
    OtherUpdate = 2,
}

/// A filter with `_par` methods.
pub(crate) trait Tuned {
    fn tuning(&mut self) -> &mut ParallelTuning;
}

/// Run `step` of `filter` as [`ParallelTuning::plan`] decides, `serial` on
/// the calling thread or `parallel` on the thread pool, and record its time.
pub(crate) fn run_step<F: Tuned, R>(
    filter: &mut F,
    step: Step,
    serial: impl FnOnce(&mut F) -> R,
    parallel: impl FnOnce(&mut F) -> R,
) -> R {
    let plan = filter.tuning().plan(step);
    let start = Instant::now();
    let result = match plan {
        Plan::Serial => serial(filter),
        Plan::Parallel => parallel(filter),
    };
    let elapsed = start.elapsed();
    filter.tuning().record(step, plan, elapsed);
    result
}

/// Every this many calls, a step whose serial time is over the budget runs
/// serially and then in parallel to measure both again.
const REMEASURE_EVERY: u32 = 64;

impl ParallelTuning {
    /// Settings with the given budget instead of the default.
    pub fn new(budget: Duration) -> Self {
        Self {
            budget: Some(budget),
            ..Self::default()
        }
    }

    /// How long a step's serial work may take before the `_par` method uses
    /// the thread pool for it: the budget that was set, or else
    /// [`Self::default_budget`].
    pub fn budget(&self) -> Duration {
        self.budget.unwrap_or_else(Self::default_budget)
    }

    /// Set the budget, replacing the default.
    pub fn set_budget(&mut self, budget: Duration) {
        self.budget = Some(budget);
    }

    /// The default budget: `2 * overhead * p / (p - 1)`, where `p` is the
    /// number of threads in the current rayon pool and `overhead` the cost of
    /// handing work to it. A step whose serial time is `t` takes about
    /// `overhead + t / p` in parallel, which is shorter once `t` exceeds
    /// `overhead * p / (p - 1)`; the factor of 2 keeps steps near that point
    /// serial. With one thread it is [`Duration::MAX`].
    ///
    /// The overhead is measured the first time it is needed in the process,
    /// in well under a millisecond, after starting the thread pool.
    pub fn default_budget() -> Duration {
        let p = rayon::current_num_threads() as u32;
        if p <= 1 {
            return Duration::MAX;
        }
        handoff_overhead() * 2 * p / (p - 1)
    }

    /// Decide how the next call of `step` runs.
    pub(crate) fn plan(&mut self, step: Step) -> Plan {
        if rayon::current_num_threads() <= 1 {
            return Plan::Serial;
        }
        let budget = self.budget();
        let timing = &mut self.steps[step as usize];
        let Some(serial) = timing.serial else {
            return Plan::Serial;
        };
        if serial <= budget {
            return Plan::Serial;
        }
        timing.calls = timing.calls.saturating_add(1);
        if timing.calls >= REMEASURE_EVERY {
            return Plan::Serial;
        }
        match timing.parallel {
            Some(parallel) if parallel >= serial => Plan::Serial,
            _ => Plan::Parallel,
        }
    }

    /// Record the time of a run of `step` that ran as `plan`.
    pub(crate) fn record(&mut self, step: Step, plan: Plan, elapsed: Duration) {
        let timing = &mut self.steps[step as usize];
        match plan {
            Plan::Serial => {
                timing.serial = Some(elapsed);
                if timing.calls >= REMEASURE_EVERY {
                    timing.calls = 0;
                    timing.parallel = None;
                }
            }
            Plan::Parallel => timing.parallel = Some(elapsed),
        }
    }
}

/// The cost of one hand-off of work to the global rayon pool, measured once
/// per process.
fn handoff_overhead() -> Duration {
    static OVERHEAD: OnceLock<Duration> = OnceLock::new();
    *OVERHEAD.get_or_init(measure_handoff)
}

/// Time an empty parallel loop with one item per pool thread: the median of
/// a few runs, after one run that starts the pool's threads.
fn measure_handoff() -> Duration {
    use rayon::prelude::*;
    let p = rayon::current_num_threads();
    let handoff = || {
        (0..p).into_par_iter().for_each(|i| {
            std::hint::black_box(i);
        })
    };
    handoff();
    let mut times = [Duration::ZERO; 15];
    for t in &mut times {
        let start = Instant::now();
        handoff();
        *t = start.elapsed();
    }
    times.sort_unstable();
    times[times.len() / 2]
}

#[cfg(test)]
mod tests {
    use super::*;

    const BUDGET: Duration = Duration::from_micros(100);

    fn us(micros: u64) -> Duration {
        Duration::from_micros(micros)
    }

    /// Plan a call of `step` and record that it took `serial` or `parallel`.
    fn call(tuning: &mut ParallelTuning, step: Step, serial: u64, parallel: u64) -> Plan {
        let plan = tuning.plan(step);
        let time = match plan {
            Plan::Serial => us(serial),
            Plan::Parallel => us(parallel),
        };
        tuning.record(step, plan, time);
        plan
    }

    fn pool() -> bool {
        rayon::current_num_threads() > 1
    }

    #[test]
    fn steps_under_the_budget_stay_serial() {
        let mut tuning = ParallelTuning::new(BUDGET);
        for _ in 0..200 {
            assert_eq!(call(&mut tuning, Step::Predict, 50, 10), Plan::Serial);
        }
    }

    #[test]
    fn steps_over_the_budget_go_parallel_when_that_is_faster() {
        if !pool() {
            return;
        }
        let mut tuning = ParallelTuning::new(BUDGET);
        let plans: Vec<Plan> = (0..200)
            .map(|_| call(&mut tuning, Step::Predict, 500, 200))
            .collect();
        // The first call is serial, then every 64th call re-measures serially.
        for (i, &plan) in plans.iter().enumerate() {
            let serial = i == 0 || i % REMEASURE_EVERY as usize == 0;
            assert_eq!(plan == Plan::Serial, serial, "call {i}");
        }
        // Each step keeps its own timing.
        assert_eq!(tuning.plan(Step::Update), Plan::Serial);
        assert_eq!(tuning.plan(Step::OtherUpdate), Plan::Serial);
    }

    #[test]
    fn steps_slower_in_parallel_stay_serial_and_are_retried() {
        if !pool() {
            return;
        }
        let mut tuning = ParallelTuning::new(BUDGET);
        let plans: Vec<Plan> = (0..200)
            .map(|_| call(&mut tuning, Step::Update, 500, 900))
            .collect();
        // Serial, one parallel trial, then serial until the re-measurement,
        // after which parallel is tried once more.
        for (i, &plan) in plans.iter().enumerate() {
            let trial = i == 1 || (i > 1 && i % REMEASURE_EVERY as usize == 1);
            assert_eq!(plan == Plan::Parallel, trial, "call {i}");
        }
    }

    #[test]
    fn a_single_thread_is_always_serial() {
        if pool() {
            return;
        }
        let mut tuning = ParallelTuning::new(Duration::ZERO);
        for _ in 0..10 {
            assert_eq!(call(&mut tuning, Step::Predict, 500, 1), Plan::Serial);
        }
    }

    #[test]
    fn default_budget_is_set_by_the_pool() {
        let budget = ParallelTuning::default_budget();
        if pool() {
            assert!(budget > Duration::ZERO && budget < Duration::from_millis(50));
        } else {
            assert_eq!(budget, Duration::MAX);
        }
        assert_eq!(ParallelTuning::default().budget(), budget);
        assert_eq!(ParallelTuning::new(us(7)).budget(), us(7));
    }
}
