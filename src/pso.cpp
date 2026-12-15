#include "pso_autotuner/pso.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <random>
#include <stdexcept>

namespace psotune {

ParticleSwarm::ParticleSwarm(std::vector<Bounds> bounds, PsoOptions options)
    : bounds_(std::move(bounds)), options_(options) {
    if (bounds_.empty()) throw std::invalid_argument("PSO needs at least one variable");
    for (const auto& b : bounds_) {
        if (!(b.upper > b.lower)) throw std::invalid_argument("each bound needs upper > lower");
    }
    if (options_.swarm_size < 1 || options_.max_iterations < 0) {
        throw std::invalid_argument("swarm_size must be >= 1 and max_iterations >= 0");
    }
    const double phi = options_.phi1 + options_.phi2;
    if (phi <= 4.0) throw std::invalid_argument("constriction needs phi1 + phi2 > 4");

    // Clerc and Kennedy (2002), with kappa = 1.
    const double chi = 2.0 / std::abs(2.0 - phi - std::sqrt(phi * phi - 4.0 * phi));
    inertia_ = chi;
    c1_ = chi * options_.phi1;
    c2_ = chi * options_.phi2;
}

Candidate ParticleSwarm::minimize(const Objective& objective, const IterationCallback& on_iteration) {
    struct Particle {
        std::vector<double> position;
        std::vector<double> velocity;
        double cost = std::numeric_limits<double>::infinity();
        Candidate best;
    };

    const std::size_t n = bounds_.size();
    std::mt19937 rng(options_.seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    std::vector<double> vmax(n);
    for (std::size_t d = 0; d < n; ++d) {
        vmax[d] = options_.velocity_fraction * (bounds_[d].upper - bounds_[d].lower);
    }

    best_history_.clear();
    records_.clear();
    Candidate global;
    global.position.assign(n, 0.0);
    double w = inertia_;

    auto record = [&](int it, int i, const Particle& p) {
        records_.push_back({it, i, p.position, p.velocity, p.cost, p.best, global});
    };

    // Initial population: uniform inside the bounds, at rest.
    std::vector<Particle> swarm(static_cast<std::size_t>(options_.swarm_size));
    for (int i = 0; i < options_.swarm_size; ++i) {
        auto& p = swarm[static_cast<std::size_t>(i)];
        p.position.resize(n);
        p.velocity.assign(n, 0.0);
        for (std::size_t d = 0; d < n; ++d) {
            p.position[d] = bounds_[d].lower + unit(rng) * (bounds_[d].upper - bounds_[d].lower);
        }
        p.cost = objective(p.position);
        p.best = {p.position, p.cost};
        if (p.cost < global.cost) global = p.best;
        record(0, i, p);
    }
    best_history_.push_back(global);
    if (on_iteration) on_iteration(0, global);

    for (int it = 1; it <= options_.max_iterations; ++it) {
        for (int i = 0; i < options_.swarm_size; ++i) {
            auto& p = swarm[static_cast<std::size_t>(i)];
            for (std::size_t d = 0; d < n; ++d) {
                double v = w * p.velocity[d] +
                           c1_ * unit(rng) * (p.best.position[d] - p.position[d]) +
                           c2_ * unit(rng) * (global.position[d] - p.position[d]);
                v = std::clamp(v, -vmax[d], vmax[d]);
                p.velocity[d] = v;
                p.position[d] = std::clamp(p.position[d] + v, bounds_[d].lower, bounds_[d].upper);
            }
            p.cost = objective(p.position);
            if (p.cost < p.best.cost) {
                p.best = {p.position, p.cost};
                if (p.best.cost < global.cost) global = p.best;
            }
            record(it, i, p);
        }
        w *= options_.inertia_damping;
        best_history_.push_back(global);
        if (on_iteration) on_iteration(it, global);
    }
    return global;
}

void ParticleSwarm::write_csv(const std::string& best_path, const std::string& particles_path) const {
    const std::size_t n = bounds_.size();

    std::ofstream best(best_path);
    if (!best) throw std::runtime_error("cannot write " + best_path);
    best << "iteration";
    for (std::size_t d = 0; d < n; ++d) best << ",x" << d;
    best << ",cost\n";
    for (std::size_t k = 0; k < best_history_.size(); ++k) {
        best << k;
        for (double x : best_history_[k].position) best << ',' << x;
        best << ',' << best_history_[k].cost << '\n';
    }

    std::ofstream parts(particles_path);
    if (!parts) throw std::runtime_error("cannot write " + particles_path);
    parts << "iteration,particle";
    for (std::size_t d = 0; d < n; ++d) parts << ",x" << d;
    for (std::size_t d = 0; d < n; ++d) parts << ",v" << d;
    parts << ",cost";
    for (std::size_t d = 0; d < n; ++d) parts << ",pbest_x" << d;
    parts << ",pbest_cost";
    for (std::size_t d = 0; d < n; ++d) parts << ",gbest_x" << d;
    parts << ",gbest_cost\n";
    for (const auto& r : records_) {
        parts << r.iteration << ',' << r.particle;
        for (double x : r.position) parts << ',' << x;
        for (double v : r.velocity) parts << ',' << v;
        parts << ',' << r.cost;
        for (double x : r.personal_best.position) parts << ',' << x;
        parts << ',' << r.personal_best.cost;
        for (double x : r.global_best.position) parts << ',' << x;
        parts << ',' << r.global_best.cost << '\n';
    }
}

}  // namespace psotune
