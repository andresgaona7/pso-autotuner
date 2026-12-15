#pragma once

// The pieces that sit between the encoders and the optimizer and make the
// score trustworthy on noisy hardware:
//
//   1. an error score for one trial (time-weighted squared error by default),
//   2. repeated trials with a Kalman-smoothed band that rejects odd trials,
//   3. an exponential fit to the oscillation peaks that catches slowly growing
//      instability within a short test.

#include <cstddef>
#include <functional>
#include <vector>

namespace psotune {

// ---------------------------------------------------------------------------
// 1. Trial score

enum class ScoreKind {
    TimeWeightedSquaredError,  // sum of t * e^2 * dt: rewards gains that settle well
    SqrtSumAbsError,           // sqrt(sum |e|): the score of an earlier tuner version
};

// Integral of t * e(t)^2, sampled every dt seconds, with t starting at 0.
double time_weighted_squared_error(const std::vector<double>& error, double dt);

// sqrt(sum |e|), unitless sum over samples.
double sqrt_sum_abs_error(const std::vector<double>& error);

double trial_score(ScoreKind kind, const std::vector<double>& error, double dt);

// ---------------------------------------------------------------------------
// 2. Rejecting odd trials

struct RobustScoreOptions {
    int trials = 10;                 // runs of the same candidate
    double band_half_width = 15.0;   // in score units
    // If > 0, the half width is this fraction of the first trial's score
    // instead, so one setting works for scores of any scale.
    double band_relative_width = 0.0;
    double process_noise = 0.05;     // q of the running-estimate filter
    double measurement_noise = 1.0;  // r of the running-estimate filter
    double initial_covariance = 1.0;
};

struct RobustScore {
    double score = 0.0;  // mean of accepted trials, +inf if none were accepted
    int accepted = 0;
    int run = 0;         // trials actually run (fewer if one was aborted)
    bool aborted = false;
};

// Runs `run_trial` several times and averages the trials that agree. A Kalman
// filter keeps a running estimate of the typical result, starting from the
// median of the first three trials; a trial further than the band half width
// from that estimate is ignored and does not move it. If a trial returns a
// non-finite score (unstable or tripped), the candidate is aborted with +inf
// and no further trials are run, which protects the machine.
RobustScore robust_score(const std::function<double()>& run_trial, const RobustScoreOptions& options = {});

// ---------------------------------------------------------------------------
// 3. Catching slow instability

struct Peak {
    double time = 0.0;
    double amplitude = 0.0;  // absolute value
};

// Indices i where signal[i] and signal[i+1] differ in sign, at least
// `min_gap` samples after the previous crossing (ignores chatter).
std::vector<std::size_t> zero_crossings(const std::vector<double>& signal, std::size_t min_gap = 3);

// Largest |signal| between each pair of consecutive zero crossings.
std::vector<Peak> half_cycle_peaks(const std::vector<double>& signal, double dt, std::size_t min_gap = 3);

struct ExponentialFit {
    double a = 0.0;          // amplitude at t = 0
    double b = 0.0;          // growth rate, 1/s (negative = decaying)
    double r_squared = 0.0;  // goodness of fit, in linear (not log) space
    bool valid = false;
};

// Least-squares fit of amplitude = a * exp(b * t), done on log(amplitude).
ExponentialFit fit_exponential(const std::vector<Peak>& peaks);

struct InstabilityOptions {
    double r_squared_threshold = 0.63;  // fit must explain the peaks this well
    double min_growth_ratio = 1.5;      // fitted last/first peak ratio
    std::size_t min_peaks = 4;
    std::size_t min_crossing_gap = 3;
};

struct InstabilityResult {
    bool unstable = false;
    ExponentialFit fit;
    std::size_t peaks = 0;
};

// Flags a signal whose peaks follow a clearly growing exponential.
InstabilityResult check_instability(const std::vector<double>& signal, double dt,
                                    const InstabilityOptions& options = {});

}  // namespace psotune
