#include <odom_variance_bridge/position_consistency.hpp>
#include <cstdlib>
#include <iostream>
#include <limits>

using lio_output::FlightResidualMonitor;
using Vector = Eigen::Vector3d;

#define CHECK(condition) do { if (!(condition)) { \
  std::cerr << __func__ << ':' << __LINE__ << ": " #condition << '\n'; \
  std::exit(EXIT_FAILURE); \
} } while (false)

constexpr int64_t stamp(int ms) { return 1000000000LL + ms * 1000000LL; }

auto sample(FlightResidualMonitor& monitor, int ms, double x, bool allow = true, int reset = 0) {
  return monitor.update_world(stamp(ms), reset, Vector(x, 0, 0), Vector::Zero(), allow);
}

void actual_residual_and_duration() {
  FlightResidualMonitor monitor;
  sample(monitor, 0, 0);
  const auto first = sample(monitor, 100, .084);
  CHECK(first.completed_window && first.completed_window->start_ns == stamp(0));
  CHECK(monitor.quality() == 0);
  const auto second = sample(monitor, 213, .170);
  CHECK(monitor.failed());
  CHECK(monitor.transition_window()->end_ns == stamp(213));
  CHECK(std::abs(second.completed_window->residual_m.norm() - .086) < 1e-12);
  // Normalized to 100 ms the second residual would be below eight cm.
  CHECK(second.residual_cm->norm() < 8.);
  const auto pending = sample(monitor, 215, .170);
  CHECK(!pending.completed_window && pending.residual_cm && monitor.failed());

  FlightResidualMonitor short_run;
  sample(short_run, 0, 0);
  sample(short_run, 100, .084);
  CHECK(!sample(short_run, 195, .170).completed_window);
  auto w = sample(short_run, 210, .175).completed_window;
  CHECK(w && w->end_ns == stamp(195) && !short_run.failed());
  sample(short_run, 304, .270);
  CHECK(short_run.failed() && short_run.transition_window()->end_ns == stamp(304));
}

void strict_threshold_and_vector_norm() {
  FlightResidualMonitor monitor;
  sample(monitor, 0, -.30);
  sample(monitor, 100, 0);
  CHECK(!monitor.failed());
  sample(monitor, 200, .080);  // Exactly eight cm ends the high streak.
  CHECK(!monitor.failed());
  const Vector step(.05, .05, .05);
  for (int i = 1; i <= 2; ++i) {
    auto w = monitor.update_world(stamp(200 + 100*i), 0, Vector(.08, 0, 0) + i*step,
                                  Vector::Zero()).completed_window;
    CHECK(w && w->residual_m.cwiseAbs().maxCoeff() < .08 && w->residual_m.norm() > .08);
    CHECK(monitor.failed() == (i == 2));
  }
}

void nearest_grid_and_two_windows_in_one_frame() {
  FlightResidualMonitor monitor;
  sample(monitor, 0, 0);
  sample(monitor, 90, 0);
  // Equidistant around 100 ms selects the earlier real sample.
  CHECK(sample(monitor, 110, 0).completed_window->end_ns == stamp(90));
  sample(monitor, 200, .10);
  sample(monitor, 299, .20);
  CHECK(!monitor.failed());
  const auto last = sample(monitor, 401, .30).completed_window;
  CHECK(monitor.failed() && last->end_ns == stamp(401));
  const auto& windows = monitor.completed_windows();
  CHECK(windows.size() == 2);
  CHECK(windows.begin()->start_ns == stamp(200) && windows.begin()->end_ns == stamp(299));
  CHECK((windows.begin()+1)->start_ns == stamp(299) && (windows.begin()+1)->end_ns == stamp(401));
  CHECK(monitor.transition_window()->start_ns == stamp(200));
  CHECK(monitor.transition_window()->end_ns == stamp(299));
}

void fault_stays_latched() {
  FlightResidualMonitor m;
  sample(m, 0, 0, false);
  sample(m, 100, 0, false);
  CHECK(m.quality() == 0);
  sample(m, 200, 0, false);
  CHECK(m.quality() == 1);
  sample(m, 300, .30, false);
  sample(m, 400, .60, false);
  CHECK(!m.failed());
  sample(m, 500, .90, true);
  CHECK(m.quality() == 0);  // Eligibility changed; start a fresh flight run.
  sample(m, 600, 1.);
  sample(m, 701, 1.1);
  CHECK(m.failed());
  sample(m, 800, 1.1);
  m.interrupt();
  CHECK(m.failed());
  sample(m, 810, 1.1, false);
  sample(m, 910, 1.1, false);
  CHECK(m.failed());
  sample(m, 1110, 1.1, false);  // Gap while landed.
  sample(m, 1210, 1.1, false);
  CHECK(m.failed());
  sample(m, 1310, 1.1, false);
  CHECK(m.quality() == -1 && !m.transition_window());
  for (int t = 1410; t <= 4410; t += 100) {
    sample(m, t, 0., true, 1);  // A new origin and continuous corrected data.
    CHECK(m.quality() == -1 && !m.transition_window());
    if (t > 1410) CHECK(m.completed_windows().size() == 1);
  }
}

void bad_samples_and_reference_changes() {
  FlightResidualMonitor m;
  sample(m, 0, 0);
  sample(m, 100, .12);
  sample(m, 200, 5., true, 1);  // A coordinate reset seeds a new interval.
  sample(m, 300, 5.12, true, 1);
  CHECK(!m.failed());
  sample(m, 300, 5.20, true, 1);  // Duplicate and backwards timestamps break the streak.
  sample(m, 290, 5.30, true, 1);
  sample(m, 390, 5.42, true, 1);
  CHECK(!m.failed());
  m.update_body(stamp(395), 1, Vector::Zero(), Eigen::Vector4d::Zero(), Vector::Zero());
  sample(m, 400, 0, true, 1);
  sample(m, 500, .12, true, 1);
  CHECK(!m.failed());
  sample(m, 520, std::numeric_limits<double>::quiet_NaN(), true, 1);
  sample(m, 600, 0, true, 1);
  sample(m, 700, .12, true, 1);
  CHECK(!m.failed());
  sample(m, 800, .24, true, 1);
  CHECK(m.failed());
}

void predictions_can_reveal_faults_but_cannot_confirm_health() {
  FlightResidualMonitor m;
  auto feed = [&](int ms, double x, bool observed) {
    return m.update_world(stamp(ms), 0, Vector(x, 0, 0), Vector::Zero(), true, observed);
  };
  for (int t : {0, 100, 200}) feed(t, 0., false);
  CHECK(m.quality() == 0);
  feed(300, .1, false);
  feed(400, .2, false);
  CHECK(m.failed());
  for (int t : {500, 600, 700}) feed(t, .2, false);
  CHECK(m.failed());
  feed(800, .2, true);
  feed(850, .2, false);  // Correct endpoints alone cannot certify this window.
  feed(900, .2, true);
  feed(1000, .2, true);
  CHECK(m.failed());
  feed(1100, .2, true);
  CHECK(m.quality() == -1 && !m.transition_window());
}

void nearest_corrected_endpoint_confirms_initial_health() {
  FlightResidualMonitor m;
  auto feed = [&](int ms, double x, bool observed) {
    return m.update_world(stamp(ms), 0, Vector(x, 0, 0), Vector::Zero(), true, observed);
  };
  // A later prediction can confirm which *earlier* corrected endpoint was nearest.
  for (int t : {2000, 2110, 2200, 2299}) feed(t, .2, true);
  CHECK(m.quality() == 1);
  m.interrupt();
  for (int t : {3000, 3100, 3199, 3299}) feed(t, .2, true);
  CHECK(m.quality() == 0); // 3199 is the chosen endpoint, only 199 ms covered.
  feed(3310, .2, false);
  CHECK(m.quality() == 1 && m.transition_window()->end_ns == stamp(3299));
}

void rotate_each_body_sample_before_integrating() {
  FlightResidualMonitor m;
  const Vector v0(1.1, -.8, .3), acceleration(-.2, .5, 1.2);
  for (const int ms : {0, 19, 57, 101, 135, 198, 214, 250, 303, 360, 400}) {
    const double t = ms * .001;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(.7 + t, Vector(1., 2., -3.).normalized()) *
                               Eigen::AngleAxisd(.3 - 2*t, Vector::UnitY()));
    const Eigen::Vector4d wxyz(q.w(), q.x(), q.y(), q.z());
    const Vector velocity = v0 + acceleration*t;
    const auto res = m.update_body(stamp(ms), 0, v0*t + .5*acceleration*t*t,
                                   wxyz, q.conjugate() * velocity);
    if (res.completed_window) CHECK(res.completed_window->residual_m.norm() < 1e-13);
  }
  CHECK(m.quality() == 1);
}

int main() {
  actual_residual_and_duration();
  strict_threshold_and_vector_norm();
  nearest_grid_and_two_windows_in_one_frame();
  fault_stays_latched();
  bad_samples_and_reference_changes();
  predictions_can_reveal_faults_but_cannot_confirm_health();
  nearest_corrected_endpoint_confirms_initial_health();
  rotate_each_body_sample_before_integrating();
}
