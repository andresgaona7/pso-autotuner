#include "pso_autotuner/safeguards.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "pso_autotuner/kalman.hpp"

namespace psotune {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
}

double time_weighted_squared_error(const std::vector<double>& error, double dt) {
    double sum = 0.0;
    for (std::size_t k = 0; k < error.size(); ++k) {
        const double t = static_cast<double>(k) * dt;
        sum += t * error[k] * error[k];
    }
    return sum * dt;
}

double sqrt_sum_abs_error(const std::vector<double>& error) {
    double sum = 0.0;
    for (double e : error) sum += std::abs(e);
    return std::sqrt(sum);
}

double trial_score(ScoreKind kind, const std::vector<double>& error, double dt) {
    switch (kind) {
        case ScoreKind::TimeWeightedSquaredError: return time_weighted_squared_error(error, dt);
        case ScoreKind::SqrtSumAbsError: return sqrt_sum_abs_error(error);
    }
    throw std::invalid_argument("unknown score kind");
}

RobustScore robust_score(const std::function<double()>& run_trial, const RobustScoreOptions& o) {
    if (o.trials < 1) throw std::invalid_argument("robust_score needs at least one trial");

    RobustScore out;
    std::vector<double> results;
    results.reserve(static_cast<std::size_t>(o.trials));

    auto run_next = [&]() {
        const double j = run_trial();
        ++out.run;
        results.push_back(j);
        return std::isfinite(j);
    };

    // Seed the band with the median of the first (up to) three trials, so a
    // single bad first trial cannot capture it.
    const int seed_count = std::min(o.trials, 3);
    for (int k = 0; k < seed_count; ++k) {
        if (!run_next()) {
            out.aborted = true;
            out.score = kInf;
            return out;
        }
    }
    std::vector<double> first(results.begin(), results.end());
    std::sort(first.begin(), first.end());
    const double seed = first[first.size() / 2];
    const double half = o.band_relative_width > 0.0 ? o.band_relative_width * std::abs(seed) : o.band_half_width;

    // Running estimate of the typical result; the band is +/- half around it.
    ScalarKalmanFilter typical(1, 0, 1, seed, o.initial_covariance, o.process_noise, o.measurement_noise);

    double sum = 0.0;
    for (int k = 0; k < o.trials; ++k) {
        if (k >= seed_count && !run_next()) {
            out.aborted = true;
            out.score = kInf;
            return out;
        }
        const double j = results[static_cast<std::size_t>(k)];
        // Test against the band first; only accepted trials move it.
        if (std::abs(j - typical.state()) <= half) {
            sum += j;
            ++out.accepted;
            typical.update(j);
        }
    }
    out.score = out.accepted > 0 ? sum / out.accepted : kInf;
    return out;
}

std::vector<std::size_t> zero_crossings(const std::vector<double>& signal, std::size_t min_gap) {
    std::vector<std::size_t> out;
    std::size_t last = 0;
    bool have_last = false;
    for (std::size_t i = 0; i + 1 < signal.size(); ++i) {
        if (std::signbit(signal[i]) != std::signbit(signal[i + 1])) {
            if (!have_last || i - last >= min_gap) {
                out.push_back(i);
                last = i;
                have_last = true;
            }
        }
    }
    return out;
}

std::vector<Peak> half_cycle_peaks(const std::vector<double>& signal, double dt, std::size_t min_gap) {
    const auto zc = zero_crossings(signal, min_gap);
    std::vector<Peak> peaks;
    for (std::size_t k = 0; k + 1 < zc.size(); ++k) {
        Peak best;
        for (std::size_t i = zc[k]; i <= zc[k + 1]; ++i) {
            const double a = std::abs(signal[i]);
            if (a > best.amplitude) best = {static_cast<double>(i) * dt, a};
        }
        if (best.amplitude > 0.0) peaks.push_back(best);
    }
    return peaks;
}

ExponentialFit fit_exponential(const std::vector<Peak>& peaks) {
    ExponentialFit fit;
    const double n = static_cast<double>(peaks.size());
    if (peaks.size() < 2) return fit;

    double st = 0, sz = 0, szt = 0, st2 = 0;
    for (const auto& p : peaks) {
        const double z = std::log(p.amplitude);
        st += p.time;
        sz += z;
        szt += p.time * z;
        st2 += p.time * p.time;
    }
    const double den = n * st2 - st * st;
    if (std::abs(den) < 1e-15) return fit;

    fit.b = (n * szt - st * sz) / den;
    fit.a = std::exp(sz / n - fit.b * st / n);

    // Coefficient of determination of the fitted curve against the peaks.
    double mean = 0;
    for (const auto& p : peaks) mean += p.amplitude;
    mean /= n;
    double ss_tot = 0, ss_res = 0;
    for (const auto& p : peaks) {
        const double pred = fit.a * std::exp(fit.b * p.time);
        ss_tot += (p.amplitude - mean) * (p.amplitude - mean);
        ss_res += (p.amplitude - pred) * (p.amplitude - pred);
    }
    fit.r_squared = ss_tot > 0 ? (ss_tot - ss_res) / ss_tot : 0.0;
    fit.valid = true;
    return fit;
}

InstabilityResult check_instability(const std::vector<double>& signal, double dt, const InstabilityOptions& o) {
    InstabilityResult out;
    const auto peaks = half_cycle_peaks(signal, dt, o.min_crossing_gap);
    out.peaks = peaks.size();
    if (peaks.size() < o.min_peaks) return out;

    out.fit = fit_exponential(peaks);
    if (!out.fit.valid) return out;

    const double span = peaks.back().time - peaks.front().time;
    const double growth = std::exp(out.fit.b * span);
    out.unstable = out.fit.r_squared >= o.r_squared_threshold && growth >= o.min_growth_ratio;
    return out;
}

}  // namespace psotune
