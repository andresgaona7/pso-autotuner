// Tunes the synchronization gains of a simulated two-motor gantry with PSO,
// then compares the synchronous error with and without the tuned controller.
//
//   tune_gantry [--frequency HZ] [--score twse|sqrt] [--particles N]
//               [--iterations N] [--trials N] [--seed N] [--out DIR]

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <utility>

#include "pso_autotuner/gantry.hpp"
#include "pso_autotuner/tuner.hpp"

using namespace psotune;

namespace {

void usage() {
    std::puts(
        "usage: tune_gantry [--frequency HZ] [--score twse|sqrt] [--particles N]\n"
        "                   [--iterations N] [--trials N] [--seed N] [--out DIR]");
}

void write_trace(const std::string& path, const TrialData& t) {
    std::ofstream f(path);
    f << "time_s,command,axis1,axis2,sync_error\n";
    for (std::size_t k = 0; k < t.time.size(); ++k) {
        f << t.time[k] << ',' << t.command[k] << ',' << t.axis1[k] << ',' << t.axis2[k] << ','
          << t.sync_error[k] << '\n';
    }
}

// Averages the error figures over several trials of the same gains.
ErrorStats average_stats(IGantry& gantry, const PidGains& gains, const MoveProfile& move, int n,
                         TrialData* last) {
    ErrorStats sum;
    for (int i = 0; i < n; ++i) {
        TrialData t = gantry.run_trial(gains, move);
        const ErrorStats s = error_stats(t);
        sum.mean_abs += s.mean_abs / n;
        sum.max_abs += s.max_abs / n;
        if (last) *last = std::move(t);
    }
    return sum;
}

}  // namespace

int main(int argc, char** argv) {
    TunerOptions opt;
    opt.kp = {0.0, 10.0};
    opt.kd = {0.0, 20.0};
    opt.pso.swarm_size = 20;
    opt.pso.max_iterations = 15;
    opt.robust.trials = 10;
    opt.robust.band_relative_width = 0.15;
    std::uint32_t seed = 1;
    std::string out_dir = ".";

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> const char* {
            if (i + 1 >= argc) {
                usage();
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--frequency") opt.move.frequency_hz = std::atof(next());
        else if (a == "--particles") opt.pso.swarm_size = std::atoi(next());
        else if (a == "--iterations") opt.pso.max_iterations = std::atoi(next());
        else if (a == "--trials") opt.robust.trials = std::atoi(next());
        else if (a == "--seed") seed = static_cast<std::uint32_t>(std::atoi(next()));
        else if (a == "--out") out_dir = next();
        else if (a == "--score") {
            const std::string s = next();
            if (s == "twse") opt.score = ScoreKind::TimeWeightedSquaredError;
            else if (s == "sqrt") opt.score = ScoreKind::SqrtSumAbsError;
            else { usage(); return 2; }
        } else {
            usage();
            return a == "--help" || a == "-h" ? 0 : 2;
        }
    }
    opt.pso.seed = seed;

    SimulatedGantry gantry({}, seed + 1000);
    GantryTuner tuner(gantry, opt);

    std::printf("Tuning sync gains on a simulated gantry: %.1f Hz sine, %d particles, %d iterations, %d trials each\n",
                opt.move.frequency_hz, opt.pso.swarm_size, opt.pso.max_iterations, opt.robust.trials);
    std::printf("Score: %s, ki held at %.1f\n\n",
                opt.score == ScoreKind::TimeWeightedSquaredError ? "time-weighted squared error" : "sqrt(sum |e|)",
                opt.fixed_ki);

    const TuneResult r = tuner.tune([](int it, const Candidate& best) {
        std::printf("  iteration %2d  best score %10.2f  kp %6.3f  kd %6.3f\n", it, best.cost, best.position[0],
                    best.position[1]);
    });

    int unstable = 0, tripped = 0;
    for (const auto& e : r.evaluations) {
        unstable += e.rejected_unstable;
        tripped += e.rejected_tripped;
    }
    std::printf("\n%zu candidates, %d trials. Rejected as unstable: %d, tripped: %d\n", r.evaluations.size(),
                r.total_trials, unstable, tripped);
    std::printf("Best gains: kp = %.3f, ki = %.3f, kd = %.3f\n\n", r.best.kp, r.best.ki, r.best.kd);

    // Compare with synchronization control switched off.
    TrialData before, after;
    const ErrorStats s0 = average_stats(gantry, {}, opt.move, 10, &before);
    const ErrorStats s1 = average_stats(gantry, r.best, opt.move, 10, &after);
    std::printf("Average |sync error| over 10 runs (simulated, encoder counts)\n");
    std::printf("  without sync control: mean %6.2f  peak %6.1f\n", s0.mean_abs, s0.max_abs);
    std::printf("  with tuned gains:     mean %6.2f  peak %6.1f\n", s1.mean_abs, s1.max_abs);
    std::printf("  reduction of the mean: %.0f%%\n", 100.0 * (1.0 - s1.mean_abs / s0.mean_abs));

    // Logs for plotting.
    std::ofstream best(out_dir + "/pso_best.csv");
    best << "iteration,kp,kd,score\n";
    for (std::size_t k = 0; k < r.best_history.size(); ++k) {
        best << k << ',' << r.best_history[k].position[0] << ',' << r.best_history[k].position[1] << ','
             << r.best_history[k].cost << '\n';
    }
    std::ofstream evals(out_dir + "/pso_evaluations.csv");
    evals << "index,kp,kd,score,trials_run,trials_accepted,unstable,tripped\n";
    for (std::size_t k = 0; k < r.evaluations.size(); ++k) {
        const auto& e = r.evaluations[k];
        evals << k << ',' << e.gains.kp << ',' << e.gains.kd << ',' << e.score << ',' << e.trials_run << ','
              << e.trials_accepted << ',' << e.rejected_unstable << ',' << e.rejected_tripped << '\n';
    }
    write_trace(out_dir + "/trace_without_control.csv", before);
    write_trace(out_dir + "/trace_tuned.csv", after);
    std::printf("\nWrote pso_best.csv, pso_evaluations.csv, trace_without_control.csv, trace_tuned.csv to %s\n",
                out_dir.c_str());
    return 0;
}
