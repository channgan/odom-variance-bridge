#pragma once
#include <algorithm>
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
  struct Result {
    std::optional<Vector> residual_cm;           // Latest completed 100 ms window, signed.
    std::optional<Vector> residual_rms_cm;       // Available after 1 s of continuous windows.
    std::optional<Vector> position_variance_m2;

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
    const Eigen::Quaterniond q(q_wxyz[0], q_wxyz[1], q_wxyz[2], q_wxyz[3]);
    if (!q_wxyz.allFinite() || q.norm() < .95 || q.norm() > 1.05) {
      *this = PositionConsistency{};
      return {};
    }
    return update_world(stamp, reset, position, q.normalized() * body_velocity);
  }

  // Compatibility with existing variance-only C++ callers.
  std::optional<Vector> update(int64_t stamp, int reset, const Vector& position,
                               const Vector& velocity) {
    return update_world(stamp, reset, position, velocity).position_variance_m2;
  }

  Result update_world(int64_t stamp, int reset, const Vector& position,
                      const Vector& velocity) {
    constexpr int64_t target = 100000000, history = 1000000000;
    const int64_t gap = stamp - previous_;
    if (!position.allFinite() || !velocity.allFinite() || stamp <= 0 ||
        (previous_ && gap == 0)) {
      *this = PositionConsistency{};
      return {};
    }
    if (!previous_ || gap < 0 || gap > target || reset != reset_ ||
        stamp - anchor_ > target * 3 / 2) {
      *this = PositionConsistency{};
      anchor_ = stamp;
      origin_ = position;
      reset_ = reset;
    } else {
      integral_ += (velocity + velocity_) * (0.5e-9 * gap);
    }
    previous_ = stamp;
    velocity_ = velocity;
    const auto elapsed = stamp - anchor_;
    if (elapsed < target) return result_;
    const Vector residual_cm = (position - origin_ - integral_) * (1e10 / elapsed);
    result_.residual_cm = residual_cm;
    windows_.push_back({anchor_, stamp, residual_cm.cwiseProduct(residual_cm)});
    anchor_ = stamp;
    origin_ = position;
    integral_.setZero();
    const auto cutoff = stamp - history;
    while (windows_.front().end <= cutoff) windows_.pop_front();
    if (windows_.front().start > cutoff) return result_;
    Vector mean_square = Vector::Zero();
    for (const auto& w : windows_)
      mean_square += w.square * (double(w.end - std::max(w.start, cutoff)) / history);
    if (!mean_square.allFinite()) {
      *this = PositionConsistency{};
      return {};
    }
    result_.residual_rms_cm = mean_square.cwiseSqrt();
    result_.position_variance_m2 = result_.residual_rms_cm->unaryExpr([](double rms_cm) {
      // Fixed reference is 1 cm per axis. Saturate at ratio 3.
      const double sigma = rms_cm <= 1 ? .01 + .09 * rms_cm
                                       : .10 + .05 * std::min(2., rms_cm - 1);
      return sigma * sigma;
    });
    return result_;
  }

 private:
  struct Window { int64_t start, end; Vector square; };
  std::deque<Window> windows_;
  int64_t anchor_ = 0, previous_ = 0;
  int reset_ = 0;
  Vector origin_ = Vector::Zero(), velocity_ = Vector::Zero(), integral_ = Vector::Zero();
  Result result_;
};
}  // namespace lio_output
