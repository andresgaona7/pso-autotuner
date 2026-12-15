#include "pso_autotuner/gantry.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace psotune {

namespace {
constexpr double kPi = 3.14159265358979323846;

double quantize(double x, double resolution) { return std::round(x / resolution) * resolution; }
}  // namespace

SimulatedGantry::SimulatedGantry(GantryModel model, std::uint32_t seed) : model_(model), rng_(seed) {
    if (model_.substeps < 1) throw std::invalid_argument("substeps must be >= 1");
    if (model_.correction_delay_samples < 0) throw std::invalid_argument("delay must be >= 0");
}

TrialData SimulatedGantry::run_trial(const PidGains& g, const MoveProfile& move) {
    ++trials_;
    const GantryModel& m = model_;
    const double dt = move.sample_time_s;
    const auto samples = static_cast<std::size_t>(std::llround(move.duration_s / dt));
    const double h = dt / m.substeps;

    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::normal_distribution<double> normal(0.0, 1.0);

    // Draw this trial's conditions.
    auto vary = [&](double nominal) {
        return nominal * (1.0 + m.friction_variation * (2.0 * unit(rng_) - 1.0));
    };
    const double fr1 = vary(m.axis1_friction);
    const double fr2 = vary(m.axis2_friction);
    const bool bump = unit(rng_) < m.bump_probability;
    const double bump_start = (0.2 + 0.6 * unit(rng_)) * move.duration_s;
    const double bump_length = 0.05;

    const double w1 = 2 * kPi * m.axis1_bandwidth_hz, w2 = 2 * kPi * m.axis2_bandwidth_hz;
    const double z1 = m.axis1_damping, z2 = m.axis2_damping;
    const double wr = 2 * kPi * move.frequency_hz;
    const double A = move.amplitude_counts;

    // Slow random force on each rail: first-order filtered white noise.
    const double tau = 0.2;
    const double alpha = std::exp(-dt / tau);
    const double sigma = m.disturbance_accel * std::sqrt(1.0 - alpha * alpha);
    double d1 = m.disturbance_accel * normal(rng_), d2 = m.disturbance_accel * normal(rng_);

    double x1 = 0, v1 = 0, x2 = 0, v2 = 0;
    double integral = 0, prev_error = 0;
    std::deque<double> pending(static_cast<std::size_t>(m.correction_delay_samples), 0.0);
    double u_applied = 0;

    TrialData out;
    out.sample_time_s = dt;
    out.time.reserve(samples);
    out.command.reserve(samples);
    out.axis1.reserve(samples);
    out.axis2.reserve(samples);
    out.sync_error.reserve(samples);

    for (std::size_t k = 0; k < samples; ++k) {
        const double t = static_cast<double>(k) * dt;

        // Read encoders and run the synchronization PID once per sample.
        const double e1 = quantize(x1, m.encoder_resolution);
        const double e2 = quantize(x2, m.encoder_resolution);
        const double err = e1 - e2;
        out.time.push_back(t);
        out.command.push_back(A * std::sin(wr * t));
        out.axis1.push_back(e1);
        out.axis2.push_back(e2);
        out.sync_error.push_back(err);
        if (std::abs(err) > m.trip_limit_counts) {
            out.tripped = true;
            break;
        }

        integral += err * dt;
        const double u = g.kp * err + g.ki * integral + g.kd * (err - prev_error);
        prev_error = err;
        pending.push_back(u);
        u_applied = pending.front();
        pending.pop_front();

        d1 = alpha * d1 + sigma * normal(rng_);
        d2 = alpha * d2 + sigma * normal(rng_);

        // Integrate the two rails between samples (semi-implicit Euler).
        for (int s = 0; s < m.substeps; ++s) {
            const double ts = t + s * h;
            const double r = A * std::sin(wr * ts);
            const double rv = A * wr * std::cos(wr * ts);
            const double c1 = r - 0.5 * u_applied;
            const double c2 = r + 0.5 * u_applied;
            const double b = (bump && ts >= bump_start && ts < bump_start + bump_length) ? m.bump_accel : 0.0;

            const double a1 = w1 * w1 * (c1 - x1) + 2 * z1 * w1 * (rv - v1) - fr1 * std::tanh(v1 / 50.0) +
                              m.coupling * (x2 - x1) + d1 + b;
            const double a2 = w2 * w2 * (c2 - x2) + 2 * z2 * w2 * (rv - v2) - fr2 * std::tanh(v2 / 50.0) +
                              m.coupling * (x1 - x2) + d2;
            v1 += a1 * h;
            v2 += a2 * h;
            x1 += v1 * h;
            x2 += v2 * h;
        }
    }
    return out;
}

ErrorStats error_stats(const TrialData& trial) {
    ErrorStats s;
    if (trial.sync_error.empty()) return s;
    for (double e : trial.sync_error) {
        s.mean_abs += std::abs(e);
        s.max_abs = std::max(s.max_abs, std::abs(e));
    }
    s.mean_abs /= static_cast<double>(trial.sync_error.size());
    return s;
}

}  // namespace psotune
