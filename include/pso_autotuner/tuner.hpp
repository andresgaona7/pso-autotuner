#pragma once

// Puts the pieces together: PSO proposes synchronization gains, each candidate
// is run several times on the gantry, odd trials are rejected, unstable or
// tripped trials get the worst possible score, and the rest are averaged.

#include <functional>
#include <limits>
#include <vector>

#include "pso_autotuner/gantry.hpp"
#include "pso_autotuner/pso.hpp"
#include "pso_autotuner/safeguards.hpp"

namespace psotune {

struct TunerOptions {
    MoveProfile move;
    ScoreKind score = ScoreKind::TimeWeightedSquaredError;
    RobustScoreOptions robust{};
    InstabilityOptions instability{};
    PsoOptions pso{};
    // The integral gain made the search unstable and slow, so it is held fixed
    // (normally at zero) and only kp and kd are searched.
    Bounds kp{0.0, 6.0};
    Bounds kd{0.0, 10.0};
    double fixed_ki = 0.0;
};

struct Evaluation {
    PidGains gains;
    double score = std::numeric_limits<double>::infinity();
    int trials_run = 0;
    int trials_accepted = 0;
    bool rejected_unstable = false;
    bool rejected_tripped = false;
};

struct TuneResult {
    PidGains best;
    double best_score = std::numeric_limits<double>::infinity();
    std::vector<Candidate> best_history;  // per PSO iteration
    std::vector<Evaluation> evaluations;  // every candidate evaluated
    int total_trials = 0;
};

class GantryTuner {
public:
    GantryTuner(IGantry& gantry, TunerOptions options);

    // Scores one set of gains using all the safeguards.
    Evaluation evaluate(const PidGains& gains);

    // Runs the full PSO search. `on_iteration` is called after each round.
    TuneResult tune(const IterationCallback& on_iteration = {});

    const TunerOptions& options() const { return options_; }

private:
    IGantry& gantry_;
    TunerOptions options_;
};

}  // namespace psotune
