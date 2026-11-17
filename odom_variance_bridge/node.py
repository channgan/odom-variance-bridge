"""ROS 1 adapter for the standalone odometry consistency estimator."""

from hashlib import sha256
import json
import math
import os
from pathlib import Path
from threading import RLock
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
import rospy
from std_msgs.msg import Empty, String

from .core import Estimator, FlightState, NoiseMapping, Sample, pose_covariance
from .consistency_table import variances_from_rms_cm


_FLIGHT_FIELDS = ("armed", "landed", "stable", "healthy")
_DIAGNOSTIC_INTERVAL_S = .5


def parse_flight_state(text: str) -> FlightState:
    """Decode a heartbeat from a flight-state adapter without coercing booleans."""
    obj = json.loads(text)
    if not isinstance(obj, dict) or set(obj) != {"flight_id", *_FLIGHT_FIELDS}:
        raise ValueError("expected flight_id, armed, landed, stable, healthy")
    if not isinstance(obj["flight_id"], str) or not obj["flight_id"].strip():
        raise ValueError("flight_id must be a nonempty string")
    if any(type(obj[key]) is not bool for key in _FLIGHT_FIELDS):
        raise ValueError("armed, landed, stable, healthy must be JSON booleans")
    return FlightState(**obj)


def _default_state_path(profile: str) -> Path:
    state_root = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state")
    tail = sha256(profile.encode("utf-8")).hexdigest()[:24] + ".json"
    return state_root / "odom_variance_bridge" / tail


def _sample(msg: Odometry) -> Sample:
    stamp = msg.header.stamp
    pos = msg.pose.pose.position
    q = msg.pose.pose.orientation
    vel = msg.twist.twist.linear
    return Sample(
        time_ns=stamp.to_nsec(),
        position=(pos.x, pos.y, pos.z),
        orientation_xyzw=(q.x, q.y, q.z, q.w),
        linear_velocity=(vel.x, vel.y, vel.z),
        frame_id=msg.header.frame_id,
        child_frame_id=msg.child_frame_id,
    )


class OdometryVarianceBridge:
    def __init__(self):
        defaults = dict(
            profile="", state_path="", flight_state_timeout_s=1.5,
            apply_covariance=False, inflate_only=True,
            min_std_m=-1., max_std_m=-1., full_scale_ratio=-1., normal_std_m=.1,
            target_s=.1, max_gap_s=.1, history_s=1., block_s=1., stable_blocks=5,
            training_s=45., startup_delay_s=2.,
            variance_model="learned_ratio",
        )

        def get(name):
            value = rospy.get_param("~" + name, defaults[name])
            expected = type(defaults[name])
            if expected is float and type(value) in (int, float):
                return float(value)
            if type(value) is not expected:
                raise ValueError("~" + name + " has the wrong parameter type")
            return value

        profile = get("profile").strip()
        if not profile:
            raise ValueError("set profile to a nonempty vehicle/sensor configuration identifier")
        state_path = get("state_path")
        self.profile = profile
        self.state_path = Path(state_path).expanduser() if state_path else _default_state_path(profile)
        self.timeout_s = get("flight_state_timeout_s")
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0:
            raise ValueError("flight_state_timeout_s must be finite and positive")

        mapping_params = {key: get(key) for key in ("min_std_m", "max_std_m", "full_scale_ratio")}
        self.variance_model = get("variance_model")
        if self.variance_model not in ("learned_ratio", "mocap_mse_v1"):
            raise ValueError("variance_model must be learned_ratio or mocap_mse_v1")
        self.apply_covariance = get("apply_covariance")
        self.inflate_only = get("inflate_only")
        self.mapping = None
        if self.variance_model == "mocap_mse_v1":
            variances_from_rms_cm((0.,0.,0.))  # Check installed table resources at startup.
        elif self.apply_covariance or any(v != -1.0 for v in mapping_params.values()):
            if any(not math.isfinite(v) or v <= 0 for v in mapping_params.values()):
                raise ValueError("set positive min_std_m, max_std_m and full_scale_ratio for mapping")
            self.mapping = NoiseMapping(normal_std_m=get("normal_std_m"), **mapping_params)

        estimator_params = ("target_s", "max_gap_s", "history_s", "block_s", "stable_blocks",
                            "training_s", "startup_delay_s")
        self.estimator = Estimator(profile, self.state_path,
                                   learn_baseline=self.variance_model == "learned_ratio",
                                   **{p: get(p) for p in estimator_params})
        self.flight = None
        self.flight_seen = -math.inf
        self.last_diagnostic = -math.inf
        self.last_summary = None

        self.lock = RLock()
        if rospy.resolve_name("odom_in") == rospy.resolve_name("odom_out"):
            raise ValueError("odom_in and odom_out must resolve to different topics")
        self.odom_pub = rospy.Publisher("odom_out", Odometry, queue_size=5)
        self.diag_pub = rospy.Publisher("~diagnostics", DiagnosticArray, queue_size=10)
        self.odom_sub = rospy.Subscriber("odom_in", Odometry, self._on_odom, queue_size=5, tcp_nodelay=True)
        self.flight_sub = rospy.Subscriber("flight_state", String, self._on_flight, queue_size=10)
        self.reset_sub = rospy.Subscriber("reset_in", Empty, self._on_reset, queue_size=10)
        self.watchdog = rospy.Timer(rospy.Duration.from_sec(min(.5, self.timeout_s / 2)), self._watchdog)
        rospy.loginfo(
            f"profile={profile}; state={self.state_path}; "
            f"covariance output={'enabled' if self.apply_covariance else 'shadow'}"
        )

    def _on_flight(self, msg: String):
        with self.lock:
            self._accept_flight(msg)

    def _accept_flight(self, msg: String):
        self._expire_flight()
        now = time.monotonic()
        try:
            state = parse_flight_state(msg.data)
        except (ValueError, TypeError) as exc:
            self.flight = None
            self.flight_seen = -math.inf
            try:
                self.estimator.update_flight(None)
            except (OSError, ValueError) as failure:
                self._diagnostic("flight_state_rejected", detail=str(failure))
                return
            self._diagnostic("invalid_flight_state", detail=str(exc))
            return

        try:
            self.estimator.update_flight(state)
        except (OSError, ValueError) as exc:
            # Retain pass-through output if on-disk baseline handling fails.
            self.flight = None
            self.flight_seen = -math.inf
            self._diagnostic("flight_state_rejected", detail=str(exc))
            return
        self.flight = state
        self.flight_seen = now

    def _on_reset(self, _msg: Empty):
        with self.lock:
            self._reset_estimator()

    def _reset_estimator(self):
        try:
            self.estimator.reset()
        except (OSError, ValueError) as exc:
            self.flight = None
            self._diagnostic("reset_failed", detail=str(exc))
            return
        self._diagnostic("source_reset")

    def _watchdog(self, _event):
        with self.lock:
            self._expire_flight()

    def _expire_flight(self):
        if self.flight is not None and time.monotonic() - self.flight_seen > self.timeout_s:
            self.flight = None
            try:
                self.estimator.update_flight(None)
            except (OSError, ValueError) as exc:
                self._diagnostic("flight_state_rejected", detail=str(exc))
                return
            self._diagnostic("flight_state_stale")

    def _on_odom(self, msg: Odometry):
        with self.lock:
            self._estimate_odom(msg)

    def _estimate_odom(self, msg: Odometry):
        self._expire_flight()
        flight = self.flight
        estimate = None
        suggested = None
        applied = False
        detail = ""
        state = "estimator_error"
        try:
            estimate = self.estimator.process(_sample(msg), flight)
            state = estimate.state
            if self.variance_model == "mocap_mse_v1" and estimate.residual_rms_cm is not None:
                suggested = variances_from_rms_cm(estimate.residual_rms_cm)
            elif estimate.ratio is not None and self.mapping is not None:
                suggested = self.mapping.variances(estimate.ratio)
            if suggested is not None:
                airborne_healthy = (flight is not None and flight.armed and
                                    not flight.landed and flight.healthy)
                if self.apply_covariance and airborne_healthy:
                    adjusted = pose_covariance(msg.pose.covariance, suggested,
                                               inflate_only=self.inflate_only)
                    msg.pose.covariance = list(adjusted)
                    applied = True
        except (OSError, ValueError) as exc:
            state = "covariance_bypassed" if estimate is not None else "estimator_error"
            detail = str(exc)

        self.odom_pub.publish(msg)
        self._diagnostic(state, estimate, suggested, applied, detail)

    def _diagnostic(self, state, estimate=None, suggested=None, applied=False, detail=""):
        now = time.monotonic()
        summary = (state, applied, detail)
        if summary == self.last_summary and now - self.last_diagnostic < _DIAGNOSTIC_INTERVAL_S:
            return
        self.last_summary = summary
        self.last_diagnostic = now
        ratio = None if estimate is None else estimate.ratio
        baseline = None if estimate is None else estimate.baseline_cm
        status = DiagnosticStatus()
        status.name = rospy.get_name() + "/consistency"
        status.hardware_id = self.profile
        status.level = DiagnosticStatus.OK if ratio is not None and not detail else DiagnosticStatus.WARN
        status.message = state
        values = {
            "variance_model": self.variance_model,
            "residual_rms_cm_xyz": None if estimate is None else estimate.residual_rms_cm,
            "ratio_xyz": ratio,
            "baseline_rms_cm_xyz": baseline,
            "baseline_source": None if estimate is None else estimate.baseline_source,
            "accepted_blocks": None if estimate is None else estimate.accepted_blocks,
            "suggested_position_variance_m2_xyz": suggested,
            "suggested_position_std_cm_xyz": None if suggested is None else [100*math.sqrt(v) for v in suggested],
            "covariance_applied": applied,
            "flight_state_fresh": self.flight is not None,
            "detail": detail,
        }
        status.values = [KeyValue(key=key, value=json.dumps(value, ensure_ascii=False))
                         for key, value in values.items()]
        packet = DiagnosticArray()
        packet.header.stamp = rospy.Time.now()
        packet.status = [status]
        self.diag_pub.publish(packet)


def main():
    rospy.init_node("odom_variance_bridge")
    try:
        node = OdometryVarianceBridge()
    except (ValueError, OSError) as exc:
        rospy.logfatal(str(exc))
        raise SystemExit(2) from exc
    rospy.spin()
