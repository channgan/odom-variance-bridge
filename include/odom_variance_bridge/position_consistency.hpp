#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <Eigen/Core>

namespace lio_output {
// ROS1 odom_variance_bridge fixed_ratio profile. Inputs share a world frame
// and refer to the same IMU origin. Output is diagonal position variance (m²).
class PositionConsistency {
 public:
  using Vector = Eigen::Vector3d;
  std::optional<Vector> update(int64_t stamp, int reset, const Vector& position,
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
    if (elapsed < target) return variance_;
    const Vector residual_cm = (position - origin_ - integral_) * (1e10 / elapsed);
    windows_.push_back({anchor_, stamp, residual_cm.cwiseProduct(residual_cm)});
    anchor_ = stamp;
    origin_ = position;
    integral_.setZero();
    const auto cutoff = stamp - history;
    while (windows_.front().end <= cutoff) windows_.pop_front();
    if (windows_.front().start > cutoff) return {};
    Vector mean_square = Vector::Zero();
    for (const auto& w : windows_)
      mean_square += w.square * (double(w.end - std::max(w.start, cutoff)) / history);
    if (!mean_square.allFinite()) {
      *this = PositionConsistency{};
      return {};
    }
    variance_ = mean_square.cwiseSqrt().unaryExpr([](double rms_cm) {
      // Fixed reference is 1 cm per axis. Saturate at ratio 3.
      const double sigma = rms_cm <= 1 ? .01 + .09 * rms_cm
                                       : .10 + .05 * std::min(2., rms_cm - 1);
      return sigma * sigma;
    });
    return variance_;
  }

 private:
  struct Window { int64_t start, end; Vector square; };
  std::deque<Window> windows_;
  int64_t anchor_ = 0, previous_ = 0;
  int reset_ = 0;
  Vector origin_ = Vector::Zero(), velocity_ = Vector::Zero(), integral_ = Vector::Zero();
  std::optional<Vector> variance_;
};
}  // namespace lio_output
