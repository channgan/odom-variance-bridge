#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <Eigen/Geometry>

namespace lio_output {
// ROS1 odom_variance_bridge fixed_ratio profile. Inputs share a world frame
// and refer to the same IMU origin. Output is diagonal position variance (m²).
class PositionConsistency {
 public:
  using Vector = Eigen::Vector3d;
  static constexpr double default_residual_limit_cm = 50.0;
  struct Measurement {
    int64_t start_ns, end_ns;
    Vector residual_m;  // Actual position delta minus integrated velocity.
  };
  struct Result {
    std::optional<Vector> residual_cm;           // Signed equivalent 100 ms residual.
    std::optional<Vector> residual_rms_cm;       // Available after 1 s of continuous windows.
    std::optional<Vector> position_variance_m2;
    std::optional<Measurement> completed_window;  // Only on a frame that completes a window.

    bool exceeds_residual_limit(double limit_cm = default_residual_limit_cm) const {
      if (!std::isfinite(limit_cm) || limit_cm <= 0.0)
        throw std::invalid_argument("residual limit must be finite and positive");
      return residual_cm && residual_cm->cwiseAbs().maxCoeff() > limit_cm;
    }
  };

  // End time of the current residual window (valid when residual_cm is set).
  int64_t residual_stamp_ns() const { return anchor_; }

  Result update_body(int64_t stamp, int reset, const Vector& position,
                     const Eigen::Vector4d& q_wxyz, const Vector& body_velocity) {
    const auto velocity = rotate_velocity(q_wxyz, body_velocity);
    if (velocity) return update_world(stamp, reset, position, *velocity);
    *this = PositionConsistency{};
    return {};
  }

  // Compatibility with existing variance-only C++ callers.
  std::optional<Vector> update(int64_t stamp, int reset, const Vector& position,
                               const Vector& velocity) {
    return update_world(stamp, reset, position, velocity).position_variance_m2;
  }

  Result update_world(int64_t stamp, int reset, const Vector& position,
                      const Vector& velocity) {
    result_.completed_window.reset();
    if (stamp <= 0 || !position.allFinite() || !velocity.allFinite() || stamp == previous_) {
      *this = PositionConsistency{};
      return {};
    }
    const int64_t gap = stamp - previous_;
    if (!previous_ || gap < 0 || gap > target_ns || reset != reset_ ||
        stamp - anchor_ > target_ns * 3 / 2) {
      seed(stamp, reset, position, velocity);
      return result_;
    }
    append(stamp, position, velocity);
    if (stamp - anchor_ >= target_ns) finish();
    return result_;
  }

 private:
  friend class FlightResidualMonitor;
  static constexpr int64_t target_ns = 100000000;
  struct Window { int64_t start, end; Vector square; };
  std::deque<Window> windows_;
  int64_t anchor_ = 0, previous_ = 0;
  int reset_ = 0;
  Vector origin_ = Vector::Zero(), position_ = Vector::Zero();
  Vector velocity_ = Vector::Zero(), integral_ = Vector::Zero();
  Result result_;

  static std::optional<Vector> rotate_velocity(const Eigen::Vector4d& q_wxyz,
                                               const Vector& body_velocity) {
    const Eigen::Quaterniond q(q_wxyz[0], q_wxyz[1], q_wxyz[2], q_wxyz[3]);
    if (!q_wxyz.allFinite() || q.norm() < .95 || q.norm() > 1.05) return std::nullopt;
    return q.normalized() * body_velocity;
  }

  void seed(int64_t stamp, int reset, const Vector& position, const Vector& velocity) {
    *this = PositionConsistency{};
    anchor_ = previous_ = stamp;
    reset_ = reset;
    origin_ = position_ = position;
    velocity_ = velocity;
  }

  void append(int64_t stamp, const Vector& position, const Vector& velocity) {
    integral_ += (velocity + velocity_) * (0.5e-9 * (stamp - previous_));
    previous_ = stamp;
    position_ = position;
    velocity_ = velocity;
  }

  void finish() {
    constexpr int64_t history = 1000000000;
    const int64_t stamp = previous_;
    const Vector residual_m = position_ - origin_ - integral_;
    const Vector residual_cm = residual_m * (1e10 / (stamp - anchor_));
    if (!residual_cm.allFinite()) {
      *this = PositionConsistency{};
      return;
    }
    result_.completed_window = Measurement{anchor_, stamp, residual_m};
    result_.residual_cm = residual_cm;
    windows_.push_back({anchor_, stamp, residual_cm.cwiseProduct(residual_cm)});
    anchor_ = stamp;
    origin_ = position_;
    integral_.setZero();
    const auto cutoff = stamp - history;
    while (windows_.front().end <= cutoff) windows_.pop_front();
    if (windows_.front().start > cutoff) return;
    Vector mean_square = Vector::Zero();
    for (const auto& w : windows_)
      mean_square += w.square * (double(w.end - std::max(w.start, cutoff)) / history);
    if (!mean_square.allFinite()) {
      *this = PositionConsistency{};
      return;
    }
    result_.residual_rms_cm = mean_square.cwiseSqrt();
    result_.position_variance_m2 = result_.residual_rms_cm->unaryExpr([](double rms_cm) {
      // Fixed reference is 1 cm per axis. Saturate at ratio 3.
      const double sigma = rms_cm <= 1 ? .01 + .09 * rms_cm
                                       : .10 + .05 * std::min(2., rms_cm - 1);
      return sigma * sigma;
    });
  }
};

// Flight monitor and log review use the same nominal 100 ms grid snapped to
// real sample endpoints. Crossing the grid confirms the nearer endpoint,
// which can be the preceding sample. No position or attitude is interpolated.
class FlightResidualMonitor {
 public:
  using Vector = PositionConsistency::Vector;
  using Result = PositionConsistency::Result;
  using Measurement = PositionConsistency::Measurement;

  // At most two grid targets can be crossed between valid samples (gap <= 150 ms).
  struct CompletedWindows {
    std::array<Measurement, 2> windows{};
    size_t count = 0;
    auto begin() const { return windows.begin(); }
    auto end() const { return begin() + count; }
    size_t size() const { return count; }
  };

  const CompletedWindows& completed_windows() const { return completed_; }
  int8_t quality() const { return quality_; }
  bool failed() const { return quality_ == -1; }
  const std::optional<Measurement>& transition_window() const { return transition_window_; }

  // Interrupt pending evidence while keeping a reported fault latched.
  void interrupt() {
    kernel_ = PositionConsistency{};
    grid_ns_ = streak_start_ns_ = last_prediction_ns_ = 0;
    completed_.count = 0;
    if (!failed()) quality_ = 0;
    transition_window_.reset();
  }

  Result update_body(int64_t stamp, int reset, const Vector& position,
                     const Eigen::Vector4d& q_wxyz, const Vector& body_velocity,
                     bool allow_trigger = true, bool sample_observed = true) {
    const auto velocity = PositionConsistency::rotate_velocity(q_wxyz, body_velocity);
    if (velocity) return update_world(stamp, reset, position, *velocity, allow_trigger, sample_observed);
    interrupt();
    return {};
  }

  Result update_world(int64_t stamp, int reset, const Vector& position, const Vector& velocity,
                      bool allow_trigger = true, bool sample_observed = true) {
    transition_window_.reset();
    completed_.count = 0;
    kernel_.result_.completed_window.reset();
    if (stamp <= 0 || !position.allFinite() || !velocity.allFinite()) {
      interrupt();
      return {};
    }
    const int64_t previous = kernel_.previous_;
    if (!previous || stamp <= previous || stamp - previous > max_window_ns ||
        reset != kernel_.reset_ || allow_trigger != allow_trigger_) {
      restart(stamp, reset, position, velocity, allow_trigger, sample_observed);
      return {};
    }

    // A jittered 10 Hz pair can straddle two grid targets. Process both in
    // order so the transition retains the first endpoint satisfying the rule.
    while (stamp - grid_ns_ >= target_ns) {
      grid_ns_ += target_ns;
      if (stamp - grid_ns_ < grid_ns_ - previous && kernel_.previous_ != stamp)
        kernel_.append(stamp, position, velocity);
      const int64_t duration = kernel_.previous_ - kernel_.anchor_;
      if (duration < target_ns / 2 || duration > max_window_ns) {
        const Vector end_position = kernel_.position_, end_velocity = kernel_.velocity_;
        kernel_.seed(kernel_.previous_, reset, end_position, end_velocity);
        streak_start_ns_ = 0;
        if (!failed()) quality_ = 0;
        continue;
      }
      kernel_.finish();
      if (kernel_.result_.completed_window) {
        const auto& window = *kernel_.result_.completed_window;
        completed_.windows[completed_.count++] = window;
        // The current sample may only confirm a previous endpoint. In that case
        // its measurement provenance belongs to the following window.
        const bool observed = last_prediction_ns_ < window.start_ns
            && (sample_observed || stamp > window.end_ns);
        observe(window, observed);
      } else {
        // Non-finite derived values also interrupt the evidence.
        restart(stamp, reset, position, velocity, allow_trigger, sample_observed);
        return {};
      }
    }
    if (kernel_.previous_ != stamp) kernel_.append(stamp, position, velocity);
    if (!sample_observed) last_prediction_ns_ = stamp;
    return kernel_.result_;
  }

 private:
  static constexpr int64_t target_ns = PositionConsistency::target_ns;
  static constexpr int64_t max_window_ns = target_ns * 3 / 2;
  PositionConsistency kernel_;
  int64_t grid_ns_ = 0, streak_start_ns_ = 0, last_prediction_ns_ = 0;
  int8_t quality_ = 0, streak_target_ = 0;
  bool allow_trigger_ = false;
  std::optional<Measurement> transition_window_;
  CompletedWindows completed_;

  void restart(int64_t stamp, int reset, const Vector& position, const Vector& velocity,
               bool allow_trigger, bool sample_observed) {
    interrupt();
    kernel_.seed(stamp, reset, position, velocity);
    grid_ns_ = stamp;
    allow_trigger_ = allow_trigger;
    if (!sample_observed) last_prediction_ns_ = stamp;
  }

  void observe(const Measurement& window, bool observed) {
    if (failed()) return;  // Keep reporting failure for this monitor instance.
    const bool high = window.residual_m.norm() > .080;
    const int8_t desired = high ? -1 : 1;
    if (desired == quality_ || (high && !allow_trigger_) || (!high && !observed)) {
      streak_start_ns_ = 0;
      return;
    }
    if (!streak_start_ns_ || desired != streak_target_) {
      streak_start_ns_ = window.start_ns;
      streak_target_ = desired;
      return;  // A single window cannot trigger a transition.
    }
    if (window.end_ns - streak_start_ns_ >= 200000000) {
      quality_ = desired;
      transition_window_ = window;
      streak_start_ns_ = 0;
    }
  }
};
}  // namespace lio_output
