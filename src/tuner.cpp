#include "pso_autotuner/tuner.hpp"

#include <limits>

namespace psotune {

GantryTuner::GantryTuner(IGantry& gantry, TunerOptions options) : gantry_(gantry), options_(options) {}

Evaluation GantryTuner::evaluate(const PidGains& gains) {
    Evaluation ev;
    ev.gains = gains;

    auto run_one = [&]() -> double {
        const TrialData trial = gantry_.run_trial(gains, options_.move);
        if (trial.tripped) {
            ev.rejected_tripped = true;
            return std::numeric_limits<double>::infinity();
        }
        if (check_instability(trial.sync_error, trial.sample_time_s, options_.instability).unstable) {
            ev.rejected_unstable = true;
            return std::numeric_limits<double>::infinity();
        }
        return trial_score(options_.score, trial.sync_error, trial.sample_time_s);
    };

    const RobustScore rs = robust_score(run_one, options_.robust);
    ev.score = rs.score;
    ev.trials_run = rs.run;
    ev.trials_accepted = rs.accepted;
    return ev;
}

TuneResult GantryTuner::tune(const IterationCallback& on_iteration) {
    TuneResult result;
    ParticleSwarm pso({options_.kp, options_.kd}, options_.pso);

    auto objective = [&](const std::vector<double>& x) {
        const Evaluation ev = evaluate({x[0], options_.fixed_ki, x[1]});
        result.total_trials += ev.trials_run;
        result.evaluations.push_back(ev);
        return ev.score;
    };

    const Candidate best = pso.minimize(objective, on_iteration);
    result.best = {best.position[0], options_.fixed_ki, best.position[1]};
    result.best_score = best.cost;
    result.best_history = pso.best_history();
    return result;
}

}  // namespace psotune
