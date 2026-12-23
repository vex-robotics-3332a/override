"""Profile a motion: runs of curves driven continuously, joined by hairpins.

Each run of consecutive curves is profiled on its own. A hairpin between two runs
sets the speed the run before must brake to and the speed the run after starts
from; when a run can't reach the hairpin's speed (a tight curve, a short line),
the hairpin takes the slower speed instead so speed never jumps at a handoff.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from hairpin import HairpinLimits
from model.motion import Curve, Hairpin, Motion
from model.robot import get_robot_specs
from motionProfiler import build_motion_profile

MAX_GEOMETRY_PASSES = 4
GEOMETRY_TOLERANCE_IN = 1e-6


@dataclass
class CurveRun:
    indices: list[int]
    curves: list[Curve]
    start_speed: float = 0.0
    end_speed: float = 0.0
    profile: list[dict] = field(default_factory=list)
    spans: list[tuple[float, float]] = field(default_factory=list)
    duration_ms: float = 0.0

    @property
    def reverse(self) -> bool:
        return bool(self.curves) and self.curves[0].reversed

    @property
    def first_speed(self) -> float:
        return abs(self.profile[0]["lv"]) if self.profile else 0.0

    @property
    def last_speed(self) -> float:
        return abs(self.profile[-1]["lv"]) if self.profile else 0.0


@dataclass
class HairpinStep:
    index: int
    hairpin: Hairpin
    entry_speed: float = 0.0
    exit_speed: float = 0.0


Step = CurveRun | HairpinStep


def split_segments(motion: Motion) -> list[Step]:
    steps: list[Step] = []
    for index, segment in enumerate(motion.segments):
        if isinstance(segment, Hairpin):
            steps.append(HairpinStep(index, segment))
        elif (
            steps
            and isinstance(steps[-1], CurveRun)
            and steps[-1].reverse == segment.reversed
        ):
            # A run is driven entirely forward or entirely reverse. A direction
            # change starts a new run, which meets the previous one at rest.
            steps[-1].indices.append(index)
            steps[-1].curves.append(segment)
        else:
            steps.append(CurveRun([index], [segment]))
    return steps


def profile_motion(motion: Motion, name: str = "motion") -> float:
    """Build one continuous profile across all segments of the motion."""
    if not motion.segments:
        motion.profile = []
        motion.time = 0.0
        motion.segment_spans = []
        return 0.0

    robot = get_robot_specs().to_profiler_robot()
    if not motion.has_hairpin():
        steps = split_segments(motion)
        for i, run in enumerate(steps):
            run.start_speed = motion.start_speed if i == 0 else 0.0
            run.end_speed = motion.end_speed if i == len(steps) - 1 else 0.0
            _profile_run(run, robot, name if len(steps) == 1 else f"{name}_{run.indices[0]}")
        _store(motion, steps)
        return motion.time

    for segment in motion.segments:
        if isinstance(segment, Hairpin):
            segment.forget_chosen_speeds()
    motion.enforce_g1()

    steps: list[Step] = []
    for _ in range(MAX_GEOMETRY_PASSES):
        steps = split_segments(motion)
        _compose(motion, steps, robot, name)
        if not _rejoin(motion):
            break
    _store(motion, steps)
    return motion.time


def _neighbours(steps: list[Step], i: int) -> tuple[Step | None, Step | None]:
    before = steps[i - 1] if i > 0 else None
    after = steps[i + 1] if i + 1 < len(steps) else None
    return before, after


def _compose(motion: Motion, steps: list[Step], robot, name: str) -> None:
    limits = HairpinLimits(robot)
    top = limits.max_speed
    hairpins = [(i, s) for i, s in enumerate(steps) if isinstance(s, HairpinStep)]

    for i, step in hairpins:
        step.entry_speed, step.exit_speed = step.hairpin.requested_speeds(limits)
        step.hairpin.profile_requested = (step.entry_speed, step.exit_speed)
    for i, step in hairpins:
        before, after = _neighbours(steps, i)
        if before is None:
            step.entry_speed = min(step.entry_speed, top * motion.start_speed / 100.0)
        elif isinstance(before, HairpinStep):
            before.exit_speed = step.entry_speed = min(before.exit_speed, step.entry_speed)
        if after is None:
            step.exit_speed = min(step.exit_speed, top * motion.end_speed / 100.0)

    def profile_runs() -> None:
        for i, step in enumerate(steps):
            if not isinstance(step, CurveRun):
                continue
            before, after = _neighbours(steps, i)
            if before is None:
                step.start_speed = motion.start_speed
            elif isinstance(before, HairpinStep):
                step.start_speed = 100.0 * before.exit_speed / top
            else:
                step.start_speed = 0.0
            if after is None:
                step.end_speed = motion.end_speed
            elif isinstance(after, HairpinStep):
                step.end_speed = 100.0 * after.entry_speed / top
            else:
                step.end_speed = 0.0
            _profile_run(step, robot, f"{name}_{step.indices[0]}")

    profile_runs()
    for i, step in hairpins:
        before, after = _neighbours(steps, i)
        if isinstance(before, CurveRun):
            step.entry_speed = min(step.entry_speed, before.last_speed)
        if isinstance(after, CurveRun):
            step.exit_speed = min(step.exit_speed, after.first_speed)
    profile_runs()

    for _, step in hairpins:
        step.hairpin.choose_speeds(step.entry_speed, step.exit_speed)


def _rejoin(motion: Motion) -> bool:
    """Re-apply joins after the hairpin speeds are chosen. True if any curve moved."""
    before = [(list(c.points), c.reversed) for c in motion.curves()]
    motion.enforce_g1()
    after = [(c.points, c.reversed) for c in motion.curves()]
    return any(
        old_reversed != new_reversed
        or any(
            abs(a[0] - b[0]) > GEOMETRY_TOLERANCE_IN or abs(a[1] - b[1]) > GEOMETRY_TOLERANCE_IN
            for a, b in zip(old_points, new_points)
        )
        for (old_points, old_reversed), (new_points, new_reversed) in zip(before, after)
    )


def _profile_run(run: CurveRun, robot, name: str) -> None:
    built = build_motion_profile(
        [curve.points for curve in run.curves],
        [curve.max_speed for curve in run.curves],
        reverse=run.reverse,
        robot=robot,
        start_speed=run.start_speed,
        end_speed=run.end_speed,
        name=name,
    )
    run.profile = built.profile
    run.spans = built.curve_spans_ms()
    run.duration_ms = built.duration_ms


def _hairpin_samples(hairpin: Hairpin) -> list[dict]:
    """Hairpin samples rounded like ``motionProfiler`` output."""
    return [
        {
            "p": tuple(round(c, 2) for c in sample["p"]),
            "lv": round(sample["lv"], 2),
            "av": round(sample["av"], 2),
            "t": round(sample["t"]),
        }
        for sample in hairpin.ensure_plan().samples
    ]


def _store(motion: Motion, steps: list[Step]) -> None:
    profile: list[dict] = []
    spans: list[tuple[float, float]] = [(0.0, 0.0)] * len(motion.segments)
    offset_ms = 0
    for step in steps:
        if isinstance(step, CurveRun):
            samples = step.profile
            for index, (start, end) in zip(step.indices, step.spans):
                spans[index] = (offset_ms + start, offset_ms + end)
        else:
            samples = _hairpin_samples(step.hairpin)
        duration_ms = samples[-1]["t"] if samples else 0
        if isinstance(step, HairpinStep):
            spans[step.index] = (float(offset_ms), float(offset_ms + duration_ms))
        # Consecutive pieces share their joining sample.
        if profile and samples:
            samples = samples[1:]
        if offset_ms == 0:
            profile.extend(samples)
        else:
            profile.extend({**sample, "t": sample["t"] + offset_ms} for sample in samples)
        offset_ms += duration_ms
    motion.profile = profile
    motion.time = float(offset_ms)
    motion.segment_spans = spans
