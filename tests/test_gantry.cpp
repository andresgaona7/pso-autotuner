#include <gtest/gtest.h>

#include <cmath>

#include "pso_autotuner/gantry.hpp"
#include "pso_autotuner/tuner.hpp"

using namespace psotune;

namespace {
double mean_error(IGantry& g, const PidGains& gains, const MoveProfile& m, int n = 5) {
    double sum = 0;
    for (int i = 0; i < n; ++i) sum += error_stats(g.run_trial(gains, m)).mean_abs;
    return sum / n;
}
}  // namespace

TEST(SimulatedGantry, RailsDriftApartWithoutSyncControl) {
    SimulatedGantry g;
    const TrialData t = g.run_trial({}, MoveProfile{});
    EXPECT_FALSE(t.tripped);
    EXPECT_EQ(t.sync_error.size(), 10000u);
    EXPECT_GT(error_stats(t).mean_abs, 5.0);
}

TEST(SimulatedGantry, ErrorGrowsWithMoveFrequency) {
    SimulatedGantry g;
    MoveProfile slow, fast;
    slow.frequency_hz = 1;
    fast.frequency_hz = 5;
    EXPECT_LT(mean_error(g, {}, slow), mean_error(g, {}, fast));
}

TEST(SimulatedGantry, ProportionalSyncGainReducesError) {
    SimulatedGantry g;
    MoveProfile m;
    EXPECT_LT(mean_error(g, {3, 0, 0}, m), 0.5 * mean_error(g, {}, m));
}

TEST(SimulatedGantry, SameSeedGivesSameTrial) {
    SimulatedGantry a({}, 42), b({}, 42);
    EXPECT_EQ(a.run_trial({2, 0, 5}, MoveProfile{}).sync_error, b.run_trial({2, 0, 5}, MoveProfile{}).sync_error);
}

TEST(SimulatedGantry, ExcessiveGainTripsTheDrive) {
    SimulatedGantry g;
    const TrialData t = g.run_trial({12, 0, 0}, MoveProfile{});
    EXPECT_TRUE(t.tripped);
    EXPECT_LT(t.sync_error.size(), 10000u);
}

TEST(GantryTuner, MarginalGainIsCaughtByThePeakFitBeforeItTrips) {
    // On the 1 Hz move, kp = 6 without damping oscillates and grows slowly:
    // the drive does not trip within 10 s, but the peak fit flags it.
    SimulatedGantry g({}, 3);
    TunerOptions o;
    o.move.frequency_hz = 1;
    o.robust.trials = 3;
    GantryTuner tuner(g, o);
    const Evaluation ev = tuner.evaluate({6, 0, 0});
    EXPECT_TRUE(ev.rejected_unstable);
    EXPECT_FALSE(ev.rejected_tripped);
    EXPECT_TRUE(std::isinf(ev.score));
}

TEST(GantryTuner, TunedGainsCutTheSyncErrorSharply) {
    SimulatedGantry g({}, 11);
    TunerOptions o;
    o.kp = {0, 10};
    o.kd = {0, 20};
    o.pso.swarm_size = 10;
    o.pso.max_iterations = 8;
    o.robust.trials = 4;
    o.robust.band_relative_width = 0.15;
    GantryTuner tuner(g, o);
    const TuneResult r = tuner.tune();

    ASSERT_TRUE(std::isfinite(r.best_score));
    EXPECT_EQ(r.best.ki, 0.0);
    EXPECT_LT(mean_error(g, r.best, o.move), 0.25 * mean_error(g, {}, o.move));
}
