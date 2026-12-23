"""Build and sample a routine-wide timed path from motion profiles."""

from __future__ import annotations

from bisect import bisect_right
from math import degrees
from typing import NamedTuple

# Insert interpolated samples when profile gaps exceed this (ms).
_DENSE_STEP_MS = 16.0


class TimedSample(NamedTuple):
    t: float
    x: float
    y: float
    heading: float
    lv: float = 0.0
    av: float = 0.0


def _lerp_heading(h0: float, h1: float, u: float) -> float:
    dh = ((h1 - h0 + 180) % 360) - 180
    return h0 + dh * u


def _lerp_sample(a: TimedSample, b: TimedSample, u: float) -> TimedSample:
    return TimedSample(
        a.t + (b.t - a.t) * u,
        a.x + (b.x - a.x) * u,
        a.y + (b.y - a.y) * u,
        _lerp_heading(a.heading, b.heading, u),
        a.lv + (b.lv - a.lv) * u,
        a.av + (b.av - a.av) * u,
    )


class Timeline:
    """Time-ordered samples (ms, pose in inches / degrees, chassis velocities) for the full routine."""

    def __init__(
        self,
        samples: list[tuple] | None = None,
        spans: dict[str, tuple[float, float]] | None = None,
    ):
        raw = [TimedSample(*s) for s in samples or [(0.0, 0.0, 0.0, 0.0)]]
        self.samples = _normalize_samples(raw)
        self._times = [s.t for s in self.samples]
        # action.key -> (start_ms, end_ms) for each motion.
        self.spans = spans or {}

    def span_of(self, action) -> tuple[float, float] | None:
        return self.spans.get(getattr(action, "key", None))

    @property
    def duration_ms(self) -> float:
        return float(self.samples[-1].t) if self.samples else 0.0

    def sample_at(self, t_ms: float) -> TimedSample:
        t_ms = max(0.0, min(float(t_ms), self.duration_ms))
        i = bisect_right(self._times, t_ms) - 1
        if i < 0:
            return self.samples[0]
        if i >= len(self.samples) - 1:
            return self.samples[-1]
        a, b = self.samples[i], self.samples[i + 1]
        if b.t <= a.t:
            return a
        return _lerp_sample(a, b, (t_ms - a.t) / (b.t - a.t))

    def pose_at(self, t_ms: float) -> tuple[float, float, float]:
        sample = self.sample_at(t_ms)
        return (sample.x, sample.y, sample.heading)

    def window(self, start_ms: float, end_ms: float) -> list[TimedSample]:
        """Samples inside [start_ms, end_ms], with interpolated samples at both edges."""
        if end_ms <= start_ms:
            return []
        lo = bisect_right(self._times, start_ms)
        hi = bisect_right(self._times, end_ms)
        inside = [s for s in self.samples[lo:hi] if start_ms < s.t < end_ms]
        return [self.sample_at(start_ms), *inside, self.sample_at(end_ms)]


def _normalize_samples(samples: list[TimedSample]) -> list[TimedSample]:
    """Drop duplicate timestamps, keep time ordered, densify large gaps."""
    if not samples:
        return [TimedSample(0.0, 0.0, 0.0, 0.0)]

    # Keep the last sample for each unique timestamp (later supersedes earlier).
    by_t: dict[float, TimedSample] = {}
    for sample in samples:
        by_t[float(sample.t)] = sample
    ordered = [by_t[t] for t in sorted(by_t)]

    dense: list[TimedSample] = [ordered[0]]
    for nxt in ordered[1:]:
        prev = dense[-1]
        dt = nxt.t - prev.t
        if dt > _DENSE_STEP_MS:
            steps = int(dt // _DENSE_STEP_MS)
            for s in range(1, steps + 1):
                u = min(1.0, (s * _DENSE_STEP_MS) / dt)
                if u >= 1.0:
                    break
                dense.append(_lerp_sample(prev, nxt, u))
        dense.append(nxt)
    return dense


def _hold(samples: list[TimedSample], t_offset: float, pose, dwell_ms: float) -> float:
    """Stay at ``pose`` for ``dwell_ms``. Returns the updated time offset."""
    x, y, heading = pose
    if not samples or samples[-1].t != t_offset:
        samples.append(TimedSample(t_offset, x, y, heading))
    dwell = max(0.0, float(dwell_ms))
    if dwell > 0:
        t_offset += dwell
        samples.append(TimedSample(t_offset, x, y, heading))
    return t_offset


def build_routine_timeline(actions) -> Timeline:
    """Stitch start dwell, code-action waits, and motion profiles into one path."""
    from ui.action_items import BreakpointAction, MotionAction, OptimizedMotionAction, StartAction

    samples: list[TimedSample] = []
    spans: dict[str, tuple[float, float]] = {}
    t_offset = 0.0
    pose = (22.0, 22.0, 0.0)

    for action in actions:
        if isinstance(action, BreakpointAction):
            if action.enabled:
                break
            continue

        if isinstance(action, StartAction):
            pose = action.end_pose()
            t_offset = _hold(samples, t_offset, pose, action.time)
            continue

        if isinstance(action, MotionAction):
            profile = action.motion.profile or []
            end = action.end_pose()
            elapsed = float(action.motion.time or (profile[-1]["t"] if profile else 0.0))
            if profile:
                for point in profile:
                    x, y, theta = point["p"]
                    samples.append(TimedSample(
                        t_offset + float(point["t"]),
                        float(x),
                        float(y),
                        degrees(float(theta)),
                        float(point.get("lv", 0.0)),
                        float(point.get("av", 0.0)),
                    ))
            elif action.motion.segments and end is not None:
                x0, y0 = action.motion.segments[0].start_point()
                samples.append(TimedSample(t_offset, x0, y0, pose[2]))
                samples.append(TimedSample(t_offset + elapsed, *end))
            else:
                continue
            if end is not None:
                pose = end
            spans[action.key] = (t_offset, t_offset + elapsed)
            t_offset += elapsed
            continue

        if isinstance(action, OptimizedMotionAction):
            profile = action.profile
            end = action.end_pose()
            elapsed = float(action.time or (profile[-1]["t"] if profile else 0.0))
            if profile:
                for point in profile:
                    x, y, theta = point["p"]
                    samples.append(TimedSample(
                        t_offset + float(point["t"]),
                        float(x),
                        float(y),
                        degrees(float(theta)),
                        float(point.get("lv", 0.0)),
                        float(point.get("av", 0.0)),
                    ))
            elif end is not None:
                start = action.path.anchors[0]
                samples.append(TimedSample(t_offset, start.x, start.y, start.heading))
                samples.append(TimedSample(t_offset + elapsed, *end))
            if end is not None:
                pose = end
            spans[action.key] = (t_offset, t_offset + elapsed)
            t_offset += elapsed
            continue

        # Code actions (and anything else without its own path) hold position.
        t_offset = _hold(samples, t_offset, pose, getattr(action, "time", 0.0) or 0.0)

    if not samples:
        samples = [TimedSample(0.0, 22.0, 22.0, 0.0)]

    return Timeline(samples, spans)
