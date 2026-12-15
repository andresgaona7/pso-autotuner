#pragma once

// A one-dimensional Kalman filter:
//   x[k+1] = a x[k] + b u[k] + w,   w ~ N(0, q)
//   z[k]   = c x[k] + v,            v ~ N(0, r)

namespace psotune {

class ScalarKalmanFilter {
public:
    ScalarKalmanFilter(double a, double b, double c, double initial_state,
                       double initial_covariance, double q, double r)
        : a_(a), b_(b), c_(c), q_(q), r_(r), x_(initial_state), p_(initial_covariance) {}

    void step(double control, double measurement) {
        const double x_pred = a_ * x_ + b_ * control;
        const double p_pred = a_ * p_ * a_ + q_;
        const double innovation = measurement - c_ * x_pred;
        const double s = c_ * p_pred * c_ + r_;
        const double k = p_pred * c_ / s;
        x_ = x_pred + k * innovation;
        p_ = (1.0 - k * c_) * p_pred;
    }

    // Filters a constant-level signal: a = c = 1, no control input.
    void update(double measurement) { step(0.0, measurement); }

    double state() const { return x_; }
    double covariance() const { return p_; }

private:
    double a_, b_, c_, q_, r_;
    double x_, p_;
};

}  // namespace psotune
