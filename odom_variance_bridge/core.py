"""Causal odometry consistency estimator. The core has no ROS dependencies."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from statistics import median
from tempfile import NamedTemporaryFile


COLD_RMS_CM = (0.12, 0.12, 0.02)
MIN_RMS_CM = (0.10, 0.10, 0.02)
MOCAP_SPEED_MODE = "mocap_speed_v1"
# (median speed in m/s, horizontal and vertical median residual RMS in mm).
# Small-aircraft mocap replay, timestamps reconstructed on a 100 Hz grid.
_MOCAP_HOVER = (0.07523634258841286, 0.139820134111523, 0.07252823878840964)
_MOCAP_MOVING = (1.2280646992812136, 1.6155954934248082, 0.10705304831756832)


def mocap_baseline_mm(speed_mps: float) -> tuple[float, float]:
    """Interpolate the horizontal and vertical reference RMS in mm.

    Supply the median 3D speed in m/s from the same second as the residual.
    Use the nearest measured endpoint outside the two representative speeds.
    """
    if not math.isfinite(speed_mps) or speed_mps < 0:
        raise ValueError("speed must be finite and nonnegative")
    low_speed, low_h, low_z = _MOCAP_HOVER
    high_speed, high_h, high_z = _MOCAP_MOVING
    if speed_mps <= low_speed:
        return low_h, low_z
    if speed_mps >= high_speed:
        return high_h, high_z
    fraction = (speed_mps - low_speed) / (high_speed - low_speed)
    return low_h + fraction * (high_h-low_h), low_z + fraction * (high_z-low_z)


@dataclass(frozen=True)
class Sample:
    time_ns: int
    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    linear_velocity: tuple[float, float, float]
    frame_id: str
    child_frame_id: str


@dataclass(frozen=True)
class FlightState:
    flight_id: str
    armed: bool
    landed: bool
    stable: bool
    healthy: bool


@dataclass(frozen=True)
class Estimate:
    ratio: tuple[float, float, float] | None
    baseline_cm: tuple[float, float, float] | None
    baseline_source: str
    state: str
    accepted_blocks: int
    window_speed_mps: float | None = None


@dataclass(frozen=True)
class NoiseMapping:
    min_std_m: float
    max_std_m: float
    full_scale_ratio: float
    normal_std_m: float = .10

    def __post_init__(self):
        values = (self.min_std_m, self.normal_std_m, self.max_std_m, self.full_scale_ratio)
        if (not all(math.isfinite(x) for x in values)
                or not 0 < self.min_std_m <= self.normal_std_m <= self.max_std_m
                or self.full_scale_ratio <= 1):
            raise ValueError("require 0 < min_std_m <= normal_std_m <= max_std_m and full_scale_ratio > 1")

    def variances(self, ratio):
        if len(ratio) != 3 or not all(math.isfinite(x) and x >= 0 for x in ratio):
            raise ValueError("expected three finite nonnegative ratios")
        output = []
        for value in ratio:
            if value <= 1:
                sigma = self.min_std_m + (self.normal_std_m - self.min_std_m) * value
            else:
                weight = min(1., (value - 1) / (self.full_scale_ratio - 1))
                sigma = self.normal_std_m + (self.max_std_m - self.normal_std_m) * weight
            output.append(sigma**2)
        return tuple(output)


def pose_covariance(original, target_variance, *, inflate_only=True):
    """Change the position marginal variances in a ROS row-major 6x6 matrix."""
    values = tuple(float(value) for value in original)
    target = tuple(float(value) for value in target_variance)
    if (len(values) != 36 or len(target) != 3 or not all(math.isfinite(x) for x in values)
            or not all(math.isfinite(x) and x > 0 for x in target)):
        raise ValueError("expected a finite 6x6 covariance and three positive target variances")
    diagonal = tuple(values[i*7] for i in range(6))
    if any(x < 0 for x in diagonal):
        raise ValueError("covariance diagonal cannot be negative")
    for i in range(6):
        for j in range(i):
            if not math.isclose(values[i*6+j], values[j*6+i], rel_tol=1e-6, abs_tol=1e-12):
                raise ValueError("covariance must be symmetric")
        if diagonal[i] == 0 and any(values[i*6+j] != 0 for j in range(6)):
            raise ValueError("zero variance cannot have nonzero cross covariance")
    output = list(values)
    if not inflate_only:
        scales = [math.sqrt(new/old) if old > 0 else 1.
                  for old, new in zip(diagonal[:3], target)] + [1.] * 3
        output = [values[i*6+j] * scales[i] * scales[j] for i in range(6) for j in range(6)]
    for i, value in enumerate(target):
        output[i*7] = max(diagonal[i], value) if inflate_only else value
    return tuple(output)


def _world_velocity(sample):
    if (not isinstance(sample.time_ns, int) or sample.time_ns < 0
            or not sample.frame_id or not sample.child_frame_id
            or len(sample.position) != 3 or len(sample.linear_velocity) != 3
            or len(sample.orientation_xyzw) != 4
            or not all(math.isfinite(x) for x in (*sample.position, *sample.linear_velocity,
                                                  *sample.orientation_xyzw))):
        raise ValueError("invalid odometry sample")
    norm = math.hypot(*sample.orientation_xyzw)
    if not .95 <= norm <= 1.05:
        raise ValueError("invalid orientation quaternion")
    x, y, z, w = (q/norm for q in sample.orientation_xyzw)
    vx, vy, vz = sample.linear_velocity
    tx, ty, tz = 2*(y*vz-z*vy), 2*(z*vx-x*vz), 2*(x*vy-y*vx)
    result = (vx+w*tx+y*tz-z*ty, vy+w*ty+z*tx-x*tz, vz+w*tz+x*ty-y*tx)
    if not all(math.isfinite(value) for value in result):
        raise ValueError("invalid rotated velocity")
    return result


class Estimator:
    """Keep one independent instance per input stream and flight-state feed."""

    def __init__(self, profile, state_path, *, target_s=.1, max_gap_s=.10, history_s=1.,
                 block_s=1., stable_blocks=3, training_s=45., startup_delay_s=2.,
                 baseline_mode="learned"):
        if baseline_mode not in ("learned", MOCAP_SPEED_MODE):
            raise ValueError("baseline_mode must be learned or mocap_speed_v1")
        durations = (target_s, max_gap_s, history_s, block_s, training_s)
        if (not isinstance(profile, str) or not profile.strip()
                or not all(math.isfinite(x) and x >= 1e-9 for x in durations)
                or not isinstance(stable_blocks, int) or stable_blocks < 3
                or not math.isfinite(startup_delay_s) or startup_delay_s < 0
                or history_s < target_s or block_s < target_s
                or startup_delay_s + block_s * stable_blocks > training_s):
            raise ValueError("invalid profile or window and calibration parameters")
        self._profile = profile
        self._motion_baseline = baseline_mode == MOCAP_SPEED_MODE
        self._path = Path(state_path).expanduser()
        (self._target, self._max_gap, self._history, self._block_length,
         self._training, self._startup_delay) = [round(x*1e9) for x in (*durations, startup_delay_s)]
        self._block_count = stable_blocks
        self._frames = None
        self._storage = {}
        self._bound = False
        self._flight = None
        self._flight_id = None
        self._airborne_at = None
        self._baseline = COLD_RMS_CM
        self._baseline_source = "default"
        self._bad_flight = False
        self._closed = False
        self._candidate_done = False
        self._blocks = []
        self._reset_windows()

    def _reset_windows(self):
        self._previous = self._anchor = None
        self._integral = [0.] * 3
        self._windows = deque()
        self._window_speeds = deque()
        self._last_speed = None
        self._last_motion_baseline = None
        self._block = []
        self._window_stable = False
        self._last_ratio = None

    def _binding(self):
        return dict(version=1, profile=self._profile, frames=list(self._frames),
                    parameters=[self._target, self._max_gap, self._history, self._block_length,
                                self._training, self._startup_delay, self._block_count])

    def _load_file(self):
        try:
            content = json.loads(self._path.read_text(encoding="utf-8"))
        except (FileNotFoundError, UnicodeError, ValueError):
            return {}
        if not isinstance(content, dict) or content.get("binding") != self._binding():
            return {}
        output = {}
        for key in ("confirmed", "pending"):
            row = content.get(key)
            if not isinstance(row, dict) or not isinstance(row.get("flight_id"), str):
                continue
            rms = row.get("rms_cm")
            if (isinstance(rms, list) and len(rms) == 3
                    and all(isinstance(value, (int, float)) and math.isfinite(value) and value >= floor
                            for value, floor in zip(rms, MIN_RMS_CM))):
                output[key] = row
        return output

    def _save(self, storage):
        self._path.parent.mkdir(parents=True, exist_ok=True)
        tmp = None
        try:
            with NamedTemporaryFile(mode="w", encoding="utf-8", dir=self._path.parent, delete=False) as handle:
                tmp = Path(handle.name)
                json.dump(dict(binding=self._binding(), **storage), handle, allow_nan=False)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp, self._path)
            if os.name == "posix":
                directory_fd = os.open(self._path.parent, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
        finally:
            if tmp is not None:
                tmp.unlink(missing_ok=True)
        self._storage = storage

    def _select_baseline(self):
        prior = self._storage.get("confirmed")
        pending = self._storage.get("pending")
        ours = pending is not None and pending["flight_id"] == self._flight_id
        if pending is not None and (ours or prior is None):
            self._baseline = tuple(pending["rms_cm"])
            self._baseline_source = "pending"
        elif prior is not None:
            self._baseline = tuple(prior["rms_cm"])
            self._baseline_source = "confirmed"
        else:
            self._baseline = COLD_RMS_CM
            self._baseline_source = "default"
        if ours:
            self._candidate_done = True
        if prior is not None and prior["flight_id"] == self._flight_id:
            self._closed = True

    def _retract(self):
        pending = self._storage.get("pending")
        if self._bound and pending is not None and pending["flight_id"] == self._flight_id:
            updated = {key: value for key, value in self._storage.items() if key != "pending"}
            self._save(updated)
            self._select_baseline()

    def reset(self):
        """Call on a source reset, including an unannounced-in-Odometry relocalization."""
        self._reset_windows()
        self._blocks.clear()
        if self._flight is not None and self._flight.armed:
            self._bad_flight = True
            self._retract()

    def update_flight(self, flight):
        """Accept a fresh state, or None when the state feed is unavailable."""
        if flight is not None and not flight.flight_id:
            flight = None
        if flight is None:
            if self._flight is not None and self._flight.armed:
                self._bad_flight = True
                self._block.clear()
                self._window_stable = False
                self._retract()
            self._flight = None
            return
        previous = self._flight
        self._flight = flight
        if self._flight_id != flight.flight_id:
            self._flight_id = flight.flight_id
            self._airborne_at = None
            self._bad_flight = self._closed = self._candidate_done = False
            self._blocks.clear()
            self._reset_windows()
            if self._bound:
                self._select_baseline()
        if not flight.healthy:
            self._bad_flight = True
            self._retract()
        if not flight.stable or not flight.armed or flight.landed or self._bad_flight:
            self._window_stable = False
            self._block.clear()
        if (previous is not None and previous.flight_id == flight.flight_id
                and previous.armed and not flight.armed and not self._closed):
            self._close(flight)

    def _close(self, flight):
        pending = self._storage.get("pending")
        if self._bound and pending is not None and pending["flight_id"] == flight.flight_id:
            updated = {key: value for key, value in self._storage.items() if key != "pending"}
            if flight.landed and flight.healthy and not self._bad_flight:
                updated["confirmed"] = pending
            self._save(updated)
        self._closed = True

    def _stable(self, time_ns):
        state = self._flight
        return (not self._motion_baseline and state is not None and state.armed
                and not state.landed and state.stable and state.healthy
                and not self._bad_flight and not self._candidate_done and not self._closed
                and self._airborne_at is not None
                and self._startup_delay <= time_ns-self._airborne_at <= self._training)

    def _candidate(self, window):
        self._block.append(window)
        if window[1] - self._block[0][0] < self._block_length:
            return
        total = sum(b-a for a,b,_ in self._block)
        squares = [sum((b-a)*r[i]**2 for a,b,r in self._block)/total for i in range(3)]
        horizontal = math.sqrt((squares[0]+squares[1])/2)
        self._blocks.append((horizontal, horizontal, math.sqrt(squares[2])))
        self._block.clear()
        if len(self._blocks) < self._block_count:
            return
        block_rms = zip(*self._blocks)
        measured = tuple(max(floor, median(axis)) for floor, axis in zip(MIN_RMS_CM, block_rms))
        prior = self._storage.get("confirmed")
        if prior is not None:
            old = prior["rms_cm"]
            if any(not .5 <= a/b <= 2 for a,b in zip(measured,old)):
                self._candidate_done = True
                return
            measured = tuple(.8*b + .2*a for a,b in zip(measured,old))
        self._save(dict(self._storage, pending=dict(flight_id=self._flight_id,
                                                    rms_cm=list(measured))))
        self._candidate_done = True
        if self._baseline_source == "default":
            self._baseline = measured
            self._baseline_source = "pending"

    def _result(self, state, ratio=None):
        if self._motion_baseline:
            return Estimate(ratio, self._last_motion_baseline, MOCAP_SPEED_MODE, state, 0, self._last_speed)
        accepted = self._block_count if self._candidate_done and not self._blocks else len(self._blocks)
        return Estimate(ratio, self._baseline, self._baseline_source, state, accepted)

    def process(self, sample, flight):
        self.update_flight(flight)
        try:
            velocity = _world_velocity(sample)
        except (ValueError, TypeError, OverflowError):
            self._reset_windows()
            return self._result("invalid_sample")
        frames = (sample.frame_id, sample.child_frame_id)
        if frames != self._frames:
            if self._frames is not None:
                self.reset()
            old_frames = self._frames
            self._frames = frames
            if not self._motion_baseline:
                try:
                    self._storage = self._load_file()
                except OSError:
                    self._frames = old_frames
                    raise
                self._bound = True
                self._select_baseline()
        if self._flight is not None and self._flight.armed and not self._flight.landed and self._airborne_at is None:
            self._airborne_at = sample.time_ns
        if self._previous is not None:
            previous, old_velocity = self._previous
            gap = sample.time_ns-previous.time_ns
            if not gap:
                return self._result("duplicate_time")
            if gap < 0:
                self.reset()
            elif gap > self._max_gap:
                self._reset_windows()
            else:
                for i in range(3):
                    self._integral[i] += .5 * (velocity[i]+old_velocity[i]) * (gap/1e9)
        self._previous = sample,velocity
        if self._anchor is None:
            self._anchor = sample
            self._window_stable = self._stable(sample.time_ns)
            return self._result("warming")
        elapsed = sample.time_ns-self._anchor.time_ns
        self._window_stable &= self._stable(sample.time_ns)
        if elapsed < self._target:
            return self._result("valid" if self._last_ratio is not None else "warming", self._last_ratio)
        if elapsed > 1.5*self._target:
            self._reset_windows()
            self._previous, self._anchor = (sample,velocity), sample
            return self._result("gap")
        # Scale the displacement discrepancy to cm per 100 ms using actual time.
        residual = tuple((sample.position[i]-self._anchor.position[i]-self._integral[i]) * 1e10/elapsed
                         for i in range(3))
        if not all(math.isfinite(value) and abs(value) <= 1e100 for value in residual):
            self._reset_windows()
            return self._result("invalid_sample")
        window = (self._anchor.time_ns,sample.time_ns,residual)
        if self._motion_baseline:
            speed = math.hypot(*self._integral) / (elapsed/1e9)
            if not math.isfinite(speed):
                self._reset_windows()
                return self._result("invalid_sample")
            self._window_speeds.append(speed)
        self._windows.append(window)
        if self._window_stable:
            self._candidate(window)
        else:
            self._block.clear()
        self._anchor = sample
        self._integral = [0.] * 3
        self._window_stable = self._stable(sample.time_ns)
        cutoff = sample.time_ns-self._history
        while self._windows and self._windows[0][1] <= cutoff:
            self._windows.popleft()
            if self._motion_baseline:
                self._window_speeds.popleft()
        if not self._windows or self._windows[0][0] > cutoff:
            return self._result("warming")
        rms = tuple(math.sqrt(sum((b-max(a,cutoff))*r[i]**2 for a,b,r in self._windows)/self._history)
                    for i in range(3))
        if self._motion_baseline:
            # Pair each speed with the same clipped duration used by the RMS.
            speed_weights = sorted((speed, b-max(a, cutoff))
                                   for (a,b,_), speed in zip(self._windows, self._window_speeds))
            elapsed_weight = 0
            for speed, weight in speed_weights:
                elapsed_weight += weight
                if 2*elapsed_weight >= self._history:
                    break
            self._last_speed = speed
            h_mm, z_mm = mocap_baseline_mm(speed)
            h_cm, z_cm = h_mm/10, z_mm/10
            self._last_motion_baseline = (h_cm, h_cm, z_cm)
            horizontal = math.hypot(*rms[:2])/math.sqrt(2)
            self._last_ratio = (horizontal/h_cm, horizontal/h_cm, rms[2]/z_cm)
        else:
            self._last_ratio = tuple(value/base for value,base in zip(rms,self._baseline))
        return self._result("valid", self._last_ratio)
