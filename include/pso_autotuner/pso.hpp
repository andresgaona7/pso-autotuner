#pragma once

// Particle swarm optimization with Clerc's constriction coefficients.
//
// The optimizer only needs a score for each candidate. It never sees a model
// of the system, which is what makes it usable on real hardware: the score can
// come straight from the sensors.

#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace psotune {

struct Bounds {
    double lower = 0.0;
    double upper = 1.0;
};

struct PsoOptions {
    int swarm_size = 20;
    int max_iterations = 30;
    double phi1 = 2.05;              // pull toward the particle's own best
    double phi2 = 2.05;              // pull toward the swarm's best
    double velocity_fraction = 0.3;  // max speed as a fraction of each range
    double inertia_damping = 1.0;    // inertia is multiplied by this each round
    std::uint32_t seed = 1;
};

struct Candidate {
    std::vector<double> position;
    double cost = std::numeric_limits<double>::infinity();
};

// One evaluation of one particle, kept for logging and plotting.
struct PsoRecord {
    int iteration = 0;  // 0 = initial population
    int particle = 0;
    std::vector<double> position;
    std::vector<double> velocity;
    double cost = 0.0;
    Candidate personal_best;
    Candidate global_best;
};

using Objective = std::function<double(const std::vector<double>&)>;
using IterationCallback = std::function<void(int iteration, const Candidate& best)>;

class ParticleSwarm {
public:
    ParticleSwarm(std::vector<Bounds> bounds, PsoOptions options = {});

    // Minimizes `objective` inside the bounds. A cost of +infinity is allowed
    // and means "never pick this candidate".
    Candidate minimize(const Objective& objective, const IterationCallback& on_iteration = {});

    // Best candidate after the initial population (index 0) and after each
    // iteration.
    const std::vector<Candidate>& best_history() const { return best_history_; }
    const std::vector<PsoRecord>& records() const { return records_; }

    double inertia() const { return inertia_; }
    double c1() const { return c1_; }
    double c2() const { return c2_; }

    // Writes the best-per-iteration history and every particle evaluation.
    void write_csv(const std::string& best_path, const std::string& particles_path) const;

private:
    std::vector<Bounds> bounds_;
    PsoOptions options_;
    double inertia_ = 0.0;
    double c1_ = 0.0;
    double c2_ = 0.0;
    std::vector<Candidate> best_history_;
    std::vector<PsoRecord> records_;
};

}  // namespace psotune
