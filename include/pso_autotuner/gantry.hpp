#pragma once

// The tuner talks to the machine only through IGantry. On the real machine an
// implementation would set the synchronization gains on the motion card, run
// the move and read both encoders. Here, SimulatedGantry stands in for it.

#include <cstdint>
#include <random>
#include <vector>

namespace psotune {

struct PidGains {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
};

// A sinusoidal move commanded to both rails at once.
struct MoveProfile {
    double frequency_hz = 3.0;
    double amplitude_counts = 1000.0;
    double duration_s = 10.0;
    double sample_time_s = 0.001;  // controller and logging period
};

struct TrialData {
    double sample_time_s = 0.001;
    std::vector<double> time;
    std::vector<double> command;     // common position command, counts
    std::vector<double> axis1;       // encoder 1, counts
    std::vector<double> axis2;       // encoder 2, counts
    std::vector<double> sync_error;  // encoder 1 - encoder 2, counts
    bool tripped = false;            // drive protection stopped the move early
};

class IGantry {
public:
    virtual ~IGantry() = default;
    // Runs one move with the given synchronization gains and returns the
    // recorded encoder data.
    virtual TrialData run_trial(const PidGains& sync_gains, const MoveProfile& move) = 0;
};

// Two position-controlled motors carrying one bridge. Each rail's drive is
// modeled as a second-order position loop with slightly different bandwidth,
// damping and friction, so the same command makes the rails drift apart. A
// stiff bridge couples them. The synchronization PID measures encoder 1 minus
// encoder 2 and adds half its output to one rail's command and subtracts half
// from the other's, with a small communication delay.
//
// Each trial draws new friction and disturbance values, and occasionally a
// mechanical bump, so repeated trials with the same gains give different
// scores, as they did on hardware. If the synchronous error exceeds the trip
// limit, the move stops, as a drive's overcurrent protection would.
struct GantryModel {
    // Per-axis drive loop: natural frequency (Hz) and damping ratio.
    double axis1_bandwidth_hz = 14.0;
    double axis2_bandwidth_hz = 11.0;
    double axis1_damping = 0.75;
    double axis2_damping = 0.65;
    // Coulomb friction expressed as an acceleration, counts/s^2.
    double axis1_friction = 9000.0;
    double axis2_friction = 14000.0;
    // Bridge coupling stiffness between the rails, 1/s^2.
    double coupling = 400.0;
    // Delay of the synchronization correction, in controller samples.
    int correction_delay_samples = 3;
    // Trial-to-trial variation.
    double friction_variation = 0.25;     // +/- fraction, uniform
    double disturbance_accel = 15000.0;   // std of a slow random force, counts/s^2
    double bump_probability = 0.1;        // chance per trial of a bump
    double bump_accel = 400000.0;         // size of the bump, counts/s^2
    double encoder_resolution = 1.0;      // counts
    double trip_limit_counts = 400.0;     // |sync error| that stops the move
    int substeps = 4;                     // integration steps per sample
};

class SimulatedGantry : public IGantry {
public:
    explicit SimulatedGantry(GantryModel model = {}, std::uint32_t seed = 7);
    TrialData run_trial(const PidGains& sync_gains, const MoveProfile& move) override;

    const GantryModel& model() const { return model_; }
    int trials_run() const { return trials_; }

private:
    GantryModel model_;
    std::mt19937 rng_;
    int trials_ = 0;
};

// Mean and max of |sync error| over a trial: the figures used to compare
// gains, independent of the score the optimizer uses.
struct ErrorStats {
    double mean_abs = 0.0;
    double max_abs = 0.0;
};
ErrorStats error_stats(const TrialData& trial);

}  // namespace psotune
