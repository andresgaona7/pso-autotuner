#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "pso_autotuner/kalman.hpp"
#include "pso_autotuner/safeguards.hpp"

using namespace psotune;

namespace {
constexpr double kPi = 3.14159265358979323846;

std::vector<double> oscillation(double growth, double freq_hz, double seconds, double dt, double amp = 10) {
    std::vector<double> s;
    for (double t = 0; t < seconds; t += dt) s.push_back(amp * std::exp(growth * t) * std::sin(2 * kPi * freq_hz * t + 0.3));
    return s;
}
}  // namespace

// --- Kalman filter --------------------------------------------------------

TEST(ScalarKalmanFilter, WithoutProcessNoiseItComputesTheRunningMean) {
    // a = c = 1, q = 0, large initial covariance: the estimate is the mean.
    ScalarKalmanFilter f(1, 0, 1, 0, 1e9, 0, 1);
    const std::vector<double> z = {4, 8, 6, 2, 10};
    double sum = 0;
    for (std::size_t k = 0; k < z.size(); ++k) {
        f.update(z[k]);
        sum += z[k];
        EXPECT_NEAR(f.state(), sum / (k + 1), 1e-6);
    }
}

TEST(ScalarKalmanFilter, TracksAStepWithProcessNoise) {
    ScalarKalmanFilter f(1, 0, 1, 0, 1, 0.05, 1);
    for (int k = 0; k < 200; ++k) f.update(50);
    EXPECT_NEAR(f.state(), 50, 1e-3);
}

// --- Scores ---------------------------------------------------------------

TEST(Score, TimeWeightedSquaredErrorByHand) {
    // t = 0, 0.5, 1.0; sum t e^2 dt = (0*4 + 0.5*1 + 1.0*9) * 0.5 = 4.75
    EXPECT_DOUBLE_EQ(time_weighted_squared_error({2, -1, 3}, 0.5), 4.75);
}

TEST(Score, TimeWeightingPenalizesLateErrorMore) {
    const std::vector<double> early = {5, 0, 0, 0}, late = {0, 0, 0, 5};
    EXPECT_LT(time_weighted_squared_error(early, 0.001), time_weighted_squared_error(late, 0.001));
}

TEST(Score, SqrtSumAbsErrorByHand) {
    EXPECT_DOUBLE_EQ(sqrt_sum_abs_error({3, -4, 9}), 4.0);
    EXPECT_DOUBLE_EQ(trial_score(ScoreKind::SqrtSumAbsError, {3, -4, 9}, 0.001), 4.0);
}

// --- Rejecting odd trials -------------------------------------------------

TEST(RobustScore, AveragesConsistentTrials) {
    const std::vector<double> results = {100, 102, 98, 101, 99};
    std::size_t i = 0;
    RobustScoreOptions o;
    o.trials = 5;
    const auto r = robust_score([&] { return results[i++]; }, o);
    EXPECT_EQ(r.accepted, 5);
    EXPECT_DOUBLE_EQ(r.score, 100.0);
}

TEST(RobustScore, IgnoresAnOddTrial) {
    const std::vector<double> results = {100, 102, 98, 101, 400, 99, 100, 101, 99, 100};
    std::size_t i = 0;
    const auto r = robust_score([&] { return results[i++]; });
    EXPECT_EQ(r.run, 10);
    EXPECT_EQ(r.accepted, 9);
    EXPECT_NEAR(r.score, 100.0, 0.5);
}

TEST(RobustScore, ABadFirstTrialDoesNotCaptureTheBand) {
    const std::vector<double> results = {400, 100, 102, 98, 101, 99};
    std::size_t i = 0;
    RobustScoreOptions o;
    o.trials = 6;
    const auto r = robust_score([&] { return results[i++]; }, o);
    EXPECT_EQ(r.accepted, 5);
    EXPECT_NEAR(r.score, 100.0, 0.5);
}

TEST(RobustScore, RelativeBandScalesWithTheScore) {
    // Same pattern, scores 1000x larger: an absolute band of 15 would reject
    // almost everything, a 15% relative band behaves as before.
    const std::vector<double> results = {1e5, 1.02e5, 0.98e5, 1.01e5, 4e5, 0.99e5};
    std::size_t i = 0;
    RobustScoreOptions o;
    o.trials = 6;
    o.band_relative_width = 0.15;
    const auto r = robust_score([&] { return results[i++]; }, o);
    EXPECT_EQ(r.accepted, 5);
    EXPECT_NEAR(r.score, 1e5, 500);
}

TEST(RobustScore, AbortsOnANonFiniteTrial) {
    int calls = 0;
    const auto r = robust_score([&] {
        ++calls;
        return calls == 3 ? std::numeric_limits<double>::infinity() : 10.0;
    });
    EXPECT_TRUE(r.aborted);
    EXPECT_EQ(calls, 3);  // no trials run after the bad one
    EXPECT_TRUE(std::isinf(r.score));
}

// --- Catching slow instability --------------------------------------------

TEST(Instability, ZeroCrossingsIgnoreChatter) {
    const std::vector<double> s = {1, -1, 1, -1, 1, 1, 1, -1, -1, -1};
    // Crossings at 0, 1, 2, 3 and 6; with a gap of 3, only 0, 3 and 6 count.
    EXPECT_EQ(zero_crossings(s, 3), (std::vector<std::size_t>{0, 3, 6}));
}

TEST(Instability, ExponentialFitRecoversGrowthRate) {
    std::vector<Peak> peaks;
    for (int k = 0; k < 10; ++k) peaks.push_back({0.5 * k, 3.0 * std::exp(0.4 * 0.5 * k)});
    const auto fit = fit_exponential(peaks);
    ASSERT_TRUE(fit.valid);
    EXPECT_NEAR(fit.a, 3.0, 1e-9);
    EXPECT_NEAR(fit.b, 0.4, 1e-9);
    EXPECT_NEAR(fit.r_squared, 1.0, 1e-9);
}

TEST(Instability, FlagsASlowlyGrowingOscillation) {
    // Grows only 2.7x over 10 s: easy to miss by eye in a short test.
    const auto s = oscillation(0.1, 3, 10, 0.001);
    const auto r = check_instability(s, 0.001);
    EXPECT_TRUE(r.unstable);
    EXPECT_NEAR(r.fit.b, 0.1, 0.01);
}

TEST(Instability, AcceptsSteadyAndDecayingOscillations) {
    EXPECT_FALSE(check_instability(oscillation(0.0, 3, 10, 0.001), 0.001).unstable);
    EXPECT_FALSE(check_instability(oscillation(-0.3, 3, 10, 0.001), 0.001).unstable);
}

TEST(Instability, IgnoresNoise) {
    std::vector<double> s;
    unsigned x = 12345;
    for (int k = 0; k < 10000; ++k) {
        x = x * 1103515245u + 12345u;
        s.push_back(static_cast<double>((x >> 16) % 7) - 3.0);
    }
    EXPECT_FALSE(check_instability(s, 0.001).unstable);
}
