"""Independent flight metrics from the original simulator's protected truth log.

This module contains no dynamics. It compares recorded actual state against the
submitted, frozen polynomial, and checks swept line segments against teacher
map geometry. The caller must protect the input log from student processes;
its CSV filename, a source hash, or a JSON 'official' flag is not authentication.
"""
import csv
import hashlib
import math
from pathlib import Path
import numpy as np

try:
    from . import trajectory
except ImportError:
    import trajectory


BODY_RADIUS_M = 0.322
SAFETY_MARGIN_M = 0.05
EXPECTED_RATE_HZ = 100.0
MAXIMUM_GAP_S = 0.05
MINIMUM_DENSITY = 0.98
ARRIVAL_RADIUS_M = 0.3
ARRIVAL_SPEED_MPS = 0.3
ARRIVAL_DWELL_S = 2.0
TERMINAL_WINDOW_S = 5.0
REFERENCE_TOLERANCE = 1e-6
TRUTH_FIELDS = ("t", "x", "y", "z", "vx", "vy", "vz", "qx", "qy", "qz", "qw", "wx", "wy", "wz")
REFERENCE_FIELDS = ("t", "x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az", "yaw", "yaw_dot")


class EvidenceError(ValueError):
    pass


class FlightFailure(ValueError):
    pass


def _read_csv(path, fields):
    path = Path(path)
    if not path.is_file() or path.stat().st_size > 128 * 1024 * 1024:
        raise EvidenceError("missing_or_oversized_csv: " + path.name)
    rows = []
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or len(reader.fieldnames) != len(set(reader.fieldnames)):
            raise EvidenceError("missing_or_duplicate_csv_columns: " + path.name)
        aliases = {name: name for name in fields}
        if "t" not in reader.fieldnames:
            aliases["t"] = "stamp" if "stamp" in reader.fieldnames else "time"
        if not all(name in reader.fieldnames for name in aliases.values()):
            raise EvidenceError("missing_csv_columns: " + path.name)
        for i, row in enumerate(reader):
            if i >= 1000000:
                raise EvidenceError("too_many_samples: " + path.name)
            try:
                values = [float(row[aliases[name]]) for name in fields]
            except (TypeError, ValueError, KeyError) as exc:
                raise EvidenceError("invalid_csv_number: " + path.name) from exc
            if not all(math.isfinite(value) for value in values):
                raise EvidenceError("nonfinite_samples: " + path.name)
            rows.append(values)
    result = np.asarray(rows, dtype=float)
    if result.ndim != 2 or len(result) < 3:
        raise EvidenceError("too_few_samples: " + path.name)
    delta = np.diff(result[:, 0])
    if np.any(delta <= 0):
        raise EvidenceError("timestamps_not_strictly_increasing: " + path.name)
    if np.max(delta) > MAXIMUM_GAP_S + 1e-8:
        raise EvidenceError("sample_gap_exceeded: " + path.name)
    return result


def _coverage(data, start, end, label):
    stamps = data[:, 0]
    # No extrapolation: the entire fixed comparison window needs real records.
    if stamps[0] > start + 1e-8 or stamps[-1] < end - 1e-8:
        raise EvidenceError("incomplete_window: " + label)
    count = int(np.sum((stamps >= start - 1e-8) & (stamps <= end + 1e-8)))
    density = count / max(1.0, (end - start) * EXPECTED_RATE_HZ)
    if density < MINIMUM_DENSITY:
        raise EvidenceError("insufficient_sample_density: " + label)
    return {"start_s": float(start), "end_s": float(end), "samples": count,
            "expected_rate_hz": EXPECTED_RATE_HZ, "sample_density_fraction": float(min(density, 1.0)),
            "maximum_gap_s": float(np.max(np.diff(stamps))), "complete": True}


def reference_rotations(acceleration):
    force = np.asarray(acceleration, dtype=float) + np.array([0.0, 0.0, 9.81])
    norms = np.linalg.norm(force, axis=1)
    if np.any(norms <= 1e-9):
        raise EvidenceError("undefined_reference_thrust")
    b3 = force / norms[:, None]
    # Every official trajectory fixes yaw at zero, independent of the controller.
    b2 = np.cross(b3, np.array([1.0, 0.0, 0.0]))
    norms = np.linalg.norm(b2, axis=1)
    if np.any(norms <= 1e-9):
        raise EvidenceError("undefined_reference_heading")
    b2 /= norms[:, None]
    return np.stack((np.cross(b2, b3), b2, b3), axis=2)


def quaternion_rotations(quaternions):
    q = np.asarray(quaternions, dtype=float)
    norms = np.linalg.norm(q, axis=1)
    if np.any(np.abs(norms - 1.0) > .02):
        raise EvidenceError("invalid_orientation_norm")
    x, y, z, w = (q / norms[:, None]).T
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]]).transpose(2, 0, 1)


def _aligned_truth(data, stamps):
    source = data.copy()
    quaternion_rotations(source[:, 7:11])
    # Keep quaternion signs continuous before interpolating an inserted boundary.
    for i in range(1, len(source)):
        if np.dot(source[i - 1, 7:11], source[i, 7:11]) < 0:
            source[i, 7:11] *= -1
    values = np.column_stack([np.interp(stamps, source[:, 0], source[:, k])
                              for k in range(1, source.shape[1])])
    return np.column_stack((stamps, values))


def _segment_hits(points, low, high):
    """Closed line-segment/AABB slabs; touching the inflated box is a failure."""
    start = points[:-1]
    delta = np.diff(points, axis=0)
    enter = np.zeros(len(start))
    leave = np.ones(len(start))
    possible = np.ones(len(start), dtype=bool)
    for axis in range(3):
        parallel = np.abs(delta[:, axis]) <= 1e-15
        possible &= ~(parallel & ((start[:, axis] < low[axis]) | (start[:, axis] > high[axis])))
        denominator = np.where(parallel, 1.0, delta[:, axis])
        first = (low[axis] - start[:, axis]) / denominator
        second = (high[axis] - start[:, axis]) / denominator
        enter = np.maximum(enter, np.where(parallel, -np.inf, np.minimum(first, second)))
        leave = np.minimum(leave, np.where(parallel, np.inf, np.maximum(first, second)))
    return possible & (enter <= leave + 1e-12)


def swept_safety(points, spec, radius=BODY_RADIUS_M, margin=SAFETY_MARGIN_M):
    """Conservative 3D swept check using boxes, not sparse point samples.

    Clearance is an L-infinity lower bound minus the enclosing body radius;
    it is intentionally conservative at obstacle corners, not exact Euclidean
    surface distance. The extra margin is separate from the body radius.
    """
    points = np.asarray(points, dtype=float)
    size = np.asarray(spec["size"], dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 2 or not np.isfinite(points).all():
        raise EvidenceError("invalid_safety_path")
    if size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0):
        raise EvidenceError("invalid_map_size")
    low = np.array([-size[0]/2, -size[1]/2, 0.0])
    high = np.array([size[0]/2, size[1]/2, size[2]])
    boundary_distance = float(min(np.min(points - low), np.min(high - points)))
    result = {"method": "swept_segments_inflated_aabb", "body_radius_m": float(radius),
              "additional_margin_m": float(margin), "collision": False,
              "out_of_bounds": boundary_distance <= radius + margin,
              "minimum_boundary_clearance_m": boundary_distance - radius,
              "minimum_obstacle_clearance_linf_m": None,
              "first_collision_segment": None, "first_collision_box": None}
    boxes = np.asarray(spec.get("boxes", []), dtype=float)
    if len(boxes):
        if boxes.ndim != 3 or boxes.shape[1:] != (2, 3) or not np.isfinite(boxes).all() or np.any(boxes[:, 1] <= boxes[:, 0]):
            raise EvidenceError("invalid_map_boxes")
        for index, box in enumerate(boxes):
            hits = _segment_hits(points, box[0] - radius - margin, box[1] + radius + margin)
            if hits.any():
                first = int(np.flatnonzero(hits)[0])
                if result["first_collision_segment"] is None or first < result["first_collision_segment"]:
                    result.update(collision=True, first_collision_segment=first, first_collision_box=index)
        # A monotone bisection measures minimum L-infinity distance of the
        # complete swept polyline to obstacle boxes, not just endpoint distance.
        lower, upper = 0.0, float(np.max(size) * 2)
        for _ in range(24):
            middle = (lower + upper) / 2
            hit = any(_segment_hits(points, b[0] - middle, b[1] + middle).any() for b in boxes)
            if hit:
                upper = middle
            else:
                lower = middle
        result["minimum_obstacle_clearance_linf_m"] = float(lower - radius)
    result["passed"] = not result["collision"] and not result["out_of_bounds"]
    return result


def _validate_reference(path, record, start, end):
    actual = _read_csv(path, REFERENCE_FIELDS)
    coverage = _coverage(actual, start, end, "reference")
    window = actual[(actual[:, 0] >= start - 1e-8) & (actual[:, 0] <= end + 1e-8)]
    expected = trajectory.evaluate(record, window[:, 0] - start)
    error = float(np.max(np.abs(window[:, 1:10] - expected)))
    yaw_error = float(np.max(np.abs(window[:, 10:12])))
    if error > REFERENCE_TOLERANCE or yaw_error > 1e-8:
        raise EvidenceError("actual_reference_mismatch: max_pva_error=" + str(error))
    return {"passed": True, "maximum_pva_error": error, "maximum_yaw_error": yaw_error,
            "tolerance": REFERENCE_TOLERANCE, "coverage": coverage}


def axis_tracking(truth_path, trajectory_record, start_s=5.0):
    """Per-axis tracking RMSE on the same window and quadrature as summarize().

    Position and velocity axes are world x, y, z. The attitude angle is the
    minimum rotation between the actual attitude and the thrust/yaw reference.
    Attitude components are the geometric error used by the inner loop,
    vee(1/2 (R_d^T R - R^T R_d)), not Euler-angle differences.
    """
    if not isinstance(start_s, (int, float)) or isinstance(start_s, bool) or not math.isfinite(start_s) or start_s < 0:
        raise EvidenceError("invalid_start_time")
    durations, _ = trajectory.coefficients(trajectory_record)
    duration = float(np.sum(durations))
    reference_end = start_s + duration
    deadline = reference_end + TERMINAL_WINDOW_S
    data = _read_csv(truth_path, TRUTH_FIELDS)
    _coverage(data, start_s, deadline, "truth")
    relevant = data[(data[:, 0] >= start_s) & (data[:, 0] <= deadline), 0]
    stamps = np.unique(np.r_[start_s, relevant, reference_end, deadline])
    aligned = _aligned_truth(data, stamps)
    expected = trajectory.evaluate(trajectory_record, stamps - start_s)
    position_error = aligned[:, 1:4] - expected[:, :3]
    velocity_error = aligned[:, 4:7] - expected[:, 3:6]
    desired_rotation = reference_rotations(expected[:, 6:9])
    actual_rotation = quaternion_rotations(aligned[:, 7:11])
    # (R_d^T R - R^T R_d) / 2, then the same vee map as the controller.
    desired_to_actual = np.einsum("nji,njk->nik", desired_rotation, actual_rotation)
    actual_to_desired = np.einsum("nji,njk->nik", actual_rotation, desired_rotation)
    skew = 0.5 * (desired_to_actual - actual_to_desired)
    attitude_error = np.column_stack((skew[:, 2, 1], skew[:, 0, 2], skew[:, 1, 0]))
    trace = np.sum(actual_rotation * desired_rotation, axis=(1, 2))
    attitude_angle = np.arccos(np.clip((trace - 1) / 2, -1.0, 1.0))

    def rms(square):
        return float(np.sqrt(np.trapz(square, stamps) / (deadline - start_s)))

    def axes(error):
        return [rms(error[:, i] ** 2) for i in range(3)]

    position_axes = axes(position_error)
    velocity_axes = axes(velocity_error)
    result = {
        "position_rmse_m": position_axes,
        "velocity_rmse_mps": velocity_axes,
        "position_rmse_norm_m": rms(np.sum(position_error ** 2, axis=1)),
        "velocity_rmse_norm_mps": rms(np.sum(velocity_error ** 2, axis=1)),
        "attitude_rmse_rad": rms(attitude_angle ** 2),
        "attitude_component_rmse_rad": axes(attitude_error),
        "time_s": stamps - start_s,
        "position_error_m": position_error,
        "velocity_error_mps": velocity_error,
        "attitude_error_rad": attitude_angle,
    }
    numbers = (position_axes + velocity_axes + result["attitude_component_rmse_rad"]
               + [result["position_rmse_norm_m"], result["velocity_rmse_norm_mps"], result["attitude_rmse_rad"]])
    if not all(math.isfinite(value) and value >= 0 for value in numbers):
        raise EvidenceError("nonfinite_metrics")
    return result


def summarize(truth_path, trajectory_record, map_spec, reference_csv=None, start_s=5.0):
    """Return status/metrics/checks/reason from a complete, protected flight log.

    Scores use [start, start+trajectory_duration+5s], including post-arrival data.
    Stable arrival requires radius<=0.3m and speed<=0.3m/s continuously for 2s,
    beginning no earlier than the reference end. Truncated or nonfinite logs
    never produce deceptively small errors; failed metrics are always null.
    """
    result = {"status": "invalid_evidence", "eligible": False, "metrics": None,
              "checks": {}, "reason": ""}
    checks = result["checks"]
    try:
        if not isinstance(trajectory_record, dict) or not isinstance(map_spec, dict):
            raise EvidenceError("missing_trajectory_or_map")
        if not isinstance(start_s, (int, float)) or not math.isfinite(start_s) or start_s < 0:
            raise EvidenceError("invalid_start_time")
        durations, _ = trajectory.coefficients(trajectory_record)
        duration = float(np.sum(durations))
        reference_end = start_s + duration
        deadline = reference_end + TERMINAL_WINDOW_S
        checks["window"] = {"start_s": float(start_s), "reference_end_s": reference_end,
                            "deadline_s": deadline, "terminal_window_s": TERMINAL_WINDOW_S}
        data = _read_csv(truth_path, TRUTH_FIELDS)
        checks["truth_sha256"] = hashlib.sha256(Path(truth_path).read_bytes()).hexdigest()
        if data[0, 0] > MAXIMUM_GAP_S or data[0, 0] < -1e-8:
            raise EvidenceError("missing_initial_state")
        checks["coverage"] = _coverage(data, start_s, deadline, "truth")
        quaternion_rotations(data[:, 7:11])
        start = np.asarray(map_spec["start"], dtype=float)
        goal = np.asarray(map_spec["goal"], dtype=float)
        if start.shape != (3,) or goal.shape != (3,) or not np.isfinite(np.r_[start, goal]).all():
            raise EvidenceError("invalid_map_endpoints")
        initial_position_error = float(np.linalg.norm(data[0, 1:4] - start))
        initial_speed = float(np.linalg.norm(data[0, 4:7]))
        q = data[0, 7:11]
        initial_angle = float(2 * np.arccos(np.clip(abs(q[3]) / np.linalg.norm(q), 0, 1)))
        checks["initial_state"] = {"position_error_m": initial_position_error,
                                   "speed_mps": initial_speed, "angle_rad": initial_angle}
        if initial_position_error > .05 or initial_speed > .05 or initial_angle > .05:
            raise EvidenceError("initial_state_mismatch")
        if reference_csv is not None:
            checks["reference"] = _validate_reference(reference_csv, trajectory_record, start_s, deadline)
        else:
            checks["reference"] = {"compared_to_ros_csv": False, "source": "frozen_polynomial_coefficients"}
        relevant = data[(data[:, 0] >= start_s) & (data[:, 0] <= deadline), 0]
        stamps = np.unique(np.r_[start_s, relevant, reference_end, deadline])
        aligned = _aligned_truth(data, stamps)
        # Validate safety from the initial state through the full deadline,
        # not only until a first entry into the goal region.
        observed = data[data[:, 0] < deadline]
        swept = np.vstack((observed[:, 1:4], aligned[-1, 1:4]))
        checks["safety"] = swept_safety(swept, map_spec)
        if not checks["safety"]["passed"]:
            reason = "obstacle_collision" if checks["safety"]["collision"] else "map_boundary_violation"
            raise FlightFailure(reason)
        inside = ((np.linalg.norm(aligned[:, 1:4] - goal, axis=1) <= ARRIVAL_RADIUS_M + 1e-10) &
                  (np.linalg.norm(aligned[:, 4:7], axis=1) <= ARRIVAL_SPEED_MPS + 1e-10))
        since, arrival = None, None
        for stamp, acceptable in zip(stamps, inside):
            if stamp < reference_end - 1e-8:
                continue
            since = (float(stamp) if since is None else since) if acceptable else None
            if since is not None and stamp - since >= ARRIVAL_DWELL_S - 1e-8:
                arrival = float(stamp)
                break
        checks["arrival"] = {"passed": arrival is not None, "stamp_s": arrival,
                              "radius_m": ARRIVAL_RADIUS_M, "speed_mps": ARRIVAL_SPEED_MPS,
                              "dwell_s": ARRIVAL_DWELL_S, "not_before_s": reference_end}
        if arrival is None:
            raise FlightFailure("stable_arrival_not_reached")
        expected = trajectory.evaluate(trajectory_record, stamps - start_s)
        desired_rotation = reference_rotations(expected[:, 6:9])
        actual_rotation = quaternion_rotations(aligned[:, 7:11])
        trace = np.sum(actual_rotation * desired_rotation, axis=(1, 2))
        angle = np.arccos(np.clip((trace - 1) / 2, -1.0, 1.0))
        def rms(square):
            return float(np.sqrt(np.trapz(square, stamps) / (deadline - start_s)))
        metrics = {"time_s": float(arrival - start_s),
                   "position_rmse_m": rms(np.sum((aligned[:, 1:4] - expected[:, :3])**2, axis=1)),
                   "velocity_rmse_mps": rms(np.sum((aligned[:, 4:7] - expected[:, 3:6])**2, axis=1)),
                   "attitude_rmse_rad": rms(angle**2)}
        if not all(math.isfinite(v) and v >= 0 for v in metrics.values()):
            raise EvidenceError("nonfinite_metrics")
        result.update(status="passed", eligible=True, metrics=metrics)
    except FlightFailure as exc:
        result.update(status="failed", reason=str(exc))
    except (EvidenceError, ValueError, KeyError, TypeError, OSError, UnicodeError, csv.Error) as exc:
        result.update(status="invalid_evidence", reason=str(exc))
    return result
