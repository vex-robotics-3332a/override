from math import atan2, cos, degrees, hypot, radians, sin

from hairpin import HairpinLimits, HairpinPlan, HairpinRequest, optimal_speeds, plan_hairpin
from model.robot import get_robot_specs

FIELD_SIZE_IN = 144.0
# Field image includes the perimeter wall; (0, 0) is the inner corner.
WALL_THICKNESS_IN = 2.0
_DEFAULT_HANDLE_IN = 6.0
SPEED_MATCH_TOLERANCE = 1e-3


def clamp_field_coord(value: float) -> float:
    return max(0.0, min(FIELD_SIZE_IN, value))


def clamp_field_point(x: float, y: float) -> tuple[float, float]:
    return (clamp_field_coord(x), clamp_field_coord(y))


def _unit(dx: float, dy: float) -> tuple[float, float]:
    length = hypot(dx, dy)
    if length < 1e-9:
        return (1.0, 0.0)
    return (dx / length, dy / length)


def _handle_length(origin, handle) -> float:
    return hypot(handle[0] - origin[0], handle[1] - origin[1])


def _heading_unit(heading_deg: float) -> tuple[float, float]:
    return _unit(cos(radians(heading_deg)), sin(radians(heading_deg)))


def apply_g1_from_pose(curve: "Curve", pose: tuple[float, float, float]) -> None:
    """Lock curve.P0 to pose and align P1 with pose heading (G1 from a prior pose).

    Reversed curves travel with opposite chassis heading, so their geometric
    entry tangent is opposite the pose heading.
    """
    x, y, heading_deg = pose
    join = clamp_field_point(x, y)
    curve.points[0] = join
    ux, uy = _heading_unit(heading_deg)
    if curve.reversed:
        ux, uy = -ux, -uy
    handle_len = _handle_length(join, curve.points[1])
    if handle_len < 1e-6:
        handle_len = _DEFAULT_HANDLE_IN
    curve.points[1] = clamp_field_point(join[0] + ux * handle_len, join[1] + uy * handle_len)
    if isinstance(curve, Line):
        _align_line(curve, join, ux, uy, keep_end=False)


def apply_g1_forward(prev: "Curve", nxt: "Curve") -> None:
    """Keep prev fixed; set nxt.P0/P1 for G1 (and G0) at the join.

    When exactly one side is reversed, the geometric tangents must oppose so
    robot heading stays continuous across the junction.
    """
    join = prev.points[3]
    nxt.points[0] = clamp_field_point(*join)
    ux, uy = _unit(join[0] - prev.points[2][0], join[1] - prev.points[2][1])
    if prev.reversed != nxt.reversed:
        ux, uy = -ux, -uy
    handle_len = _handle_length(nxt.points[0], nxt.points[1])
    if handle_len < 1e-6:
        handle_len = _DEFAULT_HANDLE_IN
    nxt.points[1] = clamp_field_point(join[0] + ux * handle_len, join[1] + uy * handle_len)
    if isinstance(nxt, Line):
        _align_line(nxt, join, ux, uy, keep_end=False)


def apply_g1_backward(prev: "Curve", nxt: "Curve") -> None:
    """Keep nxt fixed; set prev.P3/P2 for G1 (and G0) at the join.

    When exactly one side is reversed, the geometric tangents must oppose so
    robot heading stays continuous across the junction.
    """
    join = nxt.points[0]
    prev.points[3] = clamp_field_point(*join)
    ux, uy = _unit(nxt.points[1][0] - join[0], nxt.points[1][1] - join[1])
    if prev.reversed != nxt.reversed:
        ux, uy = -ux, -uy
    handle_len = _handle_length(prev.points[3], prev.points[2])
    if handle_len < 1e-6:
        handle_len = _DEFAULT_HANDLE_IN
    prev.points[2] = clamp_field_point(join[0] - ux * handle_len, join[1] - uy * handle_len)
    if isinstance(prev, Line):
        prev.straighten()


def _align_line(line: "Line", join: tuple[float, float], ux: float, uy: float, *, keep_end: bool) -> None:
    """Put a line's start on ``join`` and its direction along ``(ux, uy)``, keeping its length."""
    length = hypot(line.points[3][0] - line.points[0][0], line.points[3][1] - line.points[0][1])
    if length < 1e-6:
        length = _DEFAULT_HANDLE_IN * 3.0
    line.points[0] = join
    if not keep_end:
        line.points[3] = clamp_field_point(join[0] + ux * length, join[1] + uy * length)
    line.straighten()


class Curve:
    """A single cubic bezier segment within a motion."""

    NUM_POINTS = 4

    def __init__(self, points=None, max_speed: float = 100.0, reversed: bool = False):
        if points is None:
            points = [(0.0, 0.0)] * self.NUM_POINTS
        points = [clamp_field_point(float(p[0]), float(p[1])) for p in points]
        if len(points) != self.NUM_POINTS:
            raise ValueError(
                f"Curve requires exactly {self.NUM_POINTS} points, got {len(points)}"
            )
        self.points = points
        self.max_speed = max_speed
        self.reversed = reversed
        self.key = str(id(self))
        if isinstance(self, Line):
            self.straighten()

    @property
    def exit_reversed(self) -> bool:
        return self.reversed

    def point_at_t(self, t: float) -> tuple[float, float]:
        p0, p1, p2, p3 = self.points
        mt = 1 - t
        b0, b1, b2, b3 = mt**3, 3 * mt**2 * t, 3 * mt * t**2, t**3
        return (
            b0 * p0[0] + b1 * p1[0] + b2 * p2[0] + b3 * p3[0],
            b0 * p0[1] + b1 * p1[1] + b2 * p2[1] + b3 * p3[1],
        )

    def sample(self, n: int = 40) -> list[tuple[float, float]]:
        return [self.point_at_t(i / n) for i in range(n + 1)]

    def start_point(self) -> tuple[float, float]:
        return self.points[0]

    def end_point(self) -> tuple[float, float]:
        return self.points[3]

    def geometric_end_heading(self) -> float:
        """Path-tangent heading at P3 (ignores reversed)."""
        p2, p3 = self.points[2], self.points[3]
        dx, dy = p3[0] - p2[0], p3[1] - p2[1]
        if dx == 0 and dy == 0:
            p0 = self.points[0]
            dx, dy = p3[0] - p0[0], p3[1] - p0[1]
        return atan2(dy, dx)

    def end_heading(self) -> float:
        """Robot heading at curve end (flipped 180° when reversed)."""
        heading = self.geometric_end_heading()
        if self.reversed:
            heading += radians(180.0)
        return heading

    def end_pose(self) -> tuple[float, float, float]:
        x, y = self.end_point()
        return (x, y, degrees(self.end_heading()))

    def start_heading(self) -> float:
        """Robot heading at P0 (flipped 180° when reversed)."""
        p0, p1, p3 = self.points[0], self.points[1], self.points[3]
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        if dx == 0 and dy == 0:
            dx, dy = p3[0] - p0[0], p3[1] - p0[1]
        heading = atan2(dy, dx)
        if self.reversed:
            heading += radians(180.0)
        return heading

    def start_pose(self) -> tuple[float, float, float]:
        x, y = self.start_point()
        return (x, y, degrees(self.start_heading()))

    def start_curvature(self) -> float:
        """Signed path curvature (1/in) at P0, the same value ``motionProfiler`` uses."""
        p0, p1, p2, _ = self.points
        return _end_curvature(p0, p1, p2)

    def end_curvature(self) -> float:
        """Signed path curvature (1/in) at P3."""
        _, p1, p2, p3 = self.points
        first = (p2[0] - p1[0], p2[1] - p1[1])
        last = (p3[0] - p2[0], p3[1] - p2[1])
        length = hypot(*last)
        if length < 1e-9:
            return 0.0
        return (2.0 / 3.0) * (first[0] * last[1] - first[1] * last[0]) / length**3


class Line(Curve):
    """A straight sub-motion. The profiler drives it as a cubic with handles on the line."""

    def __init__(self, points=None, max_speed: float = 100.0, reversed: bool = False):
        if points is None:
            points = [(0.0, 0.0), (18.0, 0.0)]
        cleaned = [clamp_field_point(float(p[0]), float(p[1])) for p in points]
        if len(cleaned) == 2:
            cleaned = _line_points(cleaned[0], cleaned[1])
        elif len(cleaned) != 4:
            raise ValueError(f"Line requires 2 endpoints or 4 curve points, got {len(cleaned)}")
        super().__init__(cleaned, max_speed=max_speed, reversed=reversed)

    def straighten(self) -> None:
        self.points = _line_points(self.points[0], self.points[3])


def _line_points(start: tuple[float, float], end: tuple[float, float]) -> list[tuple[float, float]]:
    return [
        start,
        (start[0] + (end[0] - start[0]) / 3.0, start[1] + (end[1] - start[1]) / 3.0),
        (start[0] + 2.0 * (end[0] - start[0]) / 3.0, start[1] + 2.0 * (end[1] - start[1]) / 3.0),
        end,
    ]


def _end_curvature(p0, p1, p2) -> float:
    first = (p1[0] - p0[0], p1[1] - p0[1])
    second = (p2[0] - p1[0], p2[1] - p1[1])
    length = hypot(*first)
    if length < 1e-9:
        return 0.0
    return (2.0 / 3.0) * (first[0] * second[1] - first[1] * second[0]) / length**3


class Hairpin:
    """Turn in place-ish while the direction of travel flips through a stop.

    Speeds are percentages of the robot's max speed and ``angular_max`` a percentage
    of its spin rate. When a curve follows, ``pinned_end`` is that curve's start and
    the turn is the heading change between the two poses. With no following curve the
    solver chooses the end. ``entry_curvature`` / ``exit_curvature`` are the path
    curvatures of the curves on either side; the plan enters and leaves turning at
    κ·speed so the turn rate stays continuous across the joins.
    """

    def __init__(
        self,
        delta_deg: float = 180.0,
        direction: str = "left",
        optimal: bool = True,
        start_speed: float = 30.0,
        end_speed: float = 30.0,
        max_speed: float = 100.0,
        angular_max: float = 100.0,
    ):
        self.delta_deg = delta_deg
        self.direction = direction
        self.optimal = optimal
        self.max_speed = max_speed
        self.start_speed = start_speed
        self.end_speed = end_speed
        self.angular_max = angular_max
        self.start_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
        # Set from the following curve. None means the solver chooses the end.
        self.pinned_end: tuple[float, float, float] | None = None
        self.direction_manual = False
        self.entry_reversed = False
        self.entry_curvature = 0.0
        self.exit_curvature = 0.0
        self.plan: HairpinPlan | None = None
        self._plan_key = None
        self._geometry_key = None
        self._chosen_speeds: tuple[float, float] | None = None
        # Speeds the last profile asked for, before neighbouring curves clamped them.
        self.profile_requested: tuple[float, float] | None = None
        self.key = str(id(self))

    @property
    def start_speed(self) -> float:
        return self._start_speed

    @start_speed.setter
    def start_speed(self, value: float) -> None:
        self._start_speed = min(max(float(value), 0.0), self.max_speed)

    @property
    def end_speed(self) -> float:
        return self._end_speed

    @end_speed.setter
    def end_speed(self, value: float) -> None:
        self._end_speed = min(max(float(value), 0.0), self.max_speed)

    @property
    def max_speed(self) -> float:
        return self._max_speed

    @max_speed.setter
    def max_speed(self, value: float) -> None:
        self._max_speed = min(max(float(value), 0.0), 100.0)
        if hasattr(self, "_start_speed"):
            self._start_speed = min(self._start_speed, self._max_speed)
            self._end_speed = min(self._end_speed, self._max_speed)

    @property
    def exit_reversed(self) -> bool:
        return not self.entry_reversed

    @property
    def turn_rad(self) -> float:
        """Signed turn. A pinned end takes the angle from the two headings, the long way if needed."""
        if self.pinned_end is None:
            sign = 1.0 if self.direction == "left" else -1.0
            return sign * radians(self.delta_deg)
        delta = radians(self.pinned_end[2] - self.start_pose[2])
        delta = (delta + radians(180.0)) % radians(360.0) - radians(180.0)
        # Matching headings mean no turn. A chosen side takes the long way only when
        # the short heading change goes the other way.
        if self.direction_manual and abs(delta) >= radians(1.0):
            if self.direction == "left" and delta < 0:
                delta += radians(360.0)
            elif self.direction == "right" and delta > 0:
                delta -= radians(360.0)
        elif self.direction_manual and abs(delta) < radians(1.0):
            delta = radians(360.0) if self.direction == "left" else -radians(360.0)
        return delta

    def choose_shortest_direction(self) -> None:
        if self.pinned_end is None or self.direction_manual:
            return
        delta = radians(self.pinned_end[2] - self.start_pose[2])
        delta = (delta + radians(180.0)) % radians(360.0) - radians(180.0)
        self.direction = "left" if delta >= 0 else "right"

    def pin_to(self, pose: tuple[float, float, float]) -> None:
        self.pinned_end = pose
        self.choose_shortest_direction()

    def geometry_key(self) -> tuple:
        """Inputs that change the path, without solving. Used to tell a stale drawing from a current one."""
        return (
            self.start_pose,
            self.pinned_end,
            self.entry_reversed,
            round(self.turn_rad, 5),
            self.angular_max,
            self.max_speed,
            round(self.entry_curvature, 4),
            round(self.exit_curvature, 4),
            self.optimal,
            None if self.optimal else (self.start_speed, self.end_speed),
        )

    def plan_is_current(self) -> bool:
        return self.plan is not None and self._geometry_key == self.geometry_key()

    def limits(self) -> HairpinLimits:
        return HairpinLimits(get_robot_specs().to_profiler_robot())

    def speed_cap(self, limits: HairpinLimits) -> float:
        return limits.max_speed * self.max_speed / 100.0

    def request(
        self, limits: HairpinLimits, entry_speed: float | None = None, exit_speed: float | None = None
    ) -> HairpinRequest:
        x, y, heading_deg = self.start_pose
        return HairpinRequest(
            start_pose=(x, y, radians(heading_deg)),
            entry_sign=-1.0 if self.entry_reversed else 1.0,
            turn=self.turn_rad,
            speed_cap=self.speed_cap(limits),
            rate_cap=limits.spin_rate * self.angular_max / 100.0,
            entry_speed=entry_speed,
            exit_speed=exit_speed,
            entry_curvature=self.entry_curvature,
            exit_curvature=self.exit_curvature,
            end_pose=None if self.pinned_end is None else (
                self.pinned_end[0], self.pinned_end[1], radians(self.pinned_end[2])
            ),
        )

    def requested_speeds(self, limits: HairpinLimits) -> tuple[float, float]:
        """Entry and exit speeds (in/s) the hairpin asks for, before its neighbours have a say."""
        if self.optimal:
            return optimal_speeds(self.request(limits), limits)
        top = limits.max_speed
        return (top * self.start_speed / 100.0, top * self.end_speed / 100.0)

    def choose_speeds(self, entry_speed: float, exit_speed: float) -> HairpinPlan:
        self._chosen_speeds = (entry_speed, exit_speed)
        return self.ensure_plan()

    def ensure_plan(self) -> HairpinPlan:
        limits = self.limits()
        requested = self.requested_speeds(limits)
        chosen = self._chosen_speeds or requested
        unclamped = all(abs(a - b) <= SPEED_MATCH_TOLERANCE for a, b in zip(chosen, requested))
        if self.optimal and unclamped:
            request = self.request(limits)
        else:
            request = self.request(limits, *chosen)
        key = (request, limits.key())
        if key != self._plan_key or self.plan is None:
            self.plan = plan_hairpin(request, limits)
            self._plan_key = key
            self._geometry_key = self.geometry_key()
        return self.plan

    def forget_chosen_speeds(self) -> None:
        self._chosen_speeds = None

    def start_point(self) -> tuple[float, float]:
        return (self.start_pose[0], self.start_pose[1])

    def end_pose(self) -> tuple[float, float, float]:
        if self.pinned_end is not None:
            return self.pinned_end
        plan = self.plan
        if plan is None or not plan.samples:
            return self.start_pose
        x, y, theta = plan.end_pose
        return (x, y, degrees(theta))

    def end_point(self) -> tuple[float, float]:
        x, y, _ = self.end_pose()
        return (x, y)

    def sample(self, n: int | None = None) -> list[tuple[float, float]]:
        """Last solved path. Drawing never starts a solve."""
        samples = self.plan.samples if self.plan is not None else []
        if not samples:
            end = self.pinned_end or self.start_pose
            return [self.start_point(), (end[0], end[1])]
        if n is None or n >= len(samples):
            return [(s["p"][0], s["p"][1]) for s in samples]
        step = (len(samples) - 1) / n
        return [(samples[round(i * step)]["p"][0], samples[round(i * step)]["p"][1]) for i in range(n + 1)]


Segment = Curve | Hairpin


class Motion:
    """A motion action: curves and hairpins driven back to back as one profile."""

    def __init__(
        self,
        segments: list[Segment] | None = None,
        g1_continuity: bool = True,
        snap_to_previous: bool = True,
        end_speed: float = 0.0,
        start_speed: float = 0.0,
    ):
        self.segments: list[Segment] = segments if segments is not None else []
        self.g1_continuity = g1_continuity
        self.snap_to_previous = snap_to_previous
        # Percent of robot max speed at the start / end of the motion (0 = at rest).
        self.start_speed = start_speed
        self.end_speed = end_speed
        self.profile: list[dict] | None = None
        self.time: float = 0.0
        # (start_ms, end_ms) of each segment within ``profile``.
        self.segment_spans: list[tuple[float, float]] = []

    def curves(self) -> list[Curve]:
        return [s for s in self.segments if isinstance(s, Curve)]

    def has_hairpin(self) -> bool:
        return any(isinstance(s, Hairpin) for s in self.segments)

    def segment_label(self, index: int) -> str:
        """``Curve 2`` / ``Hairpin 1``: each kind is numbered on its own."""
        kind = type(self.segments[index])
        number = sum(1 for s in self.segments[: index + 1] if type(s) is kind)
        return f"{kind.__name__} {number}"

    def follows_hairpin(self, index: int) -> bool:
        return 0 < index < len(self.segments) and isinstance(self.segments[index - 1], Hairpin)

    def end_pose(self) -> tuple[float, float, float] | None:
        if not self.segments:
            return None
        return self.segments[-1].end_pose()

    def total_time(self) -> float:
        return float(self.time)

    def _snap_start_from_pose(self, pose: tuple[float, float, float]) -> None:
        if not self.segments:
            return
        first = self.segments[0]
        if isinstance(first, Hairpin):
            first.start_pose = pose
        elif self.g1_continuity:
            apply_g1_from_pose(first, pose)
        else:
            x, y, _ = pose
            join = clamp_field_point(x, y)
            if isinstance(first, Line):
                dx = first.points[3][0] - first.points[0][0]
                dy = first.points[3][1] - first.points[0][1]
                first.points[0] = join
                first.points[3] = clamp_field_point(join[0] + dx, join[1] + dy)
                first.straighten()
            else:
                first.points[0] = join

    def join_to_previous(self, index: int) -> None:
        if index > 0:
            self._join(index - 1)

    def _join(self, index: int) -> None:
        """Make segment ``index + 1`` continue from segment ``index``."""
        prev, nxt = self.segments[index], self.segments[index + 1]
        if isinstance(nxt, Hairpin):
            if isinstance(prev, Hairpin):
                prev.exit_curvature = 0.0
            nxt.entry_curvature = prev.end_curvature() if isinstance(prev, Curve) else 0.0
            nxt.start_pose = prev.end_pose()
            nxt.entry_reversed = prev.exit_reversed
        elif isinstance(prev, Hairpin):
            nxt.reversed = prev.exit_reversed
            # The curve owns the end pose; its handles are what the user drags.
            prev.pin_to(nxt.start_pose())
            prev.exit_curvature = nxt.start_curvature()
        elif self.g1_continuity:
            apply_g1_forward(prev, nxt)
        elif isinstance(nxt, Line):
            dx = nxt.points[3][0] - nxt.points[0][0]
            dy = nxt.points[3][1] - nxt.points[0][1]
            join = prev.end_point()
            nxt.points[0] = join
            nxt.points[3] = clamp_field_point(join[0] + dx, join[1] + dy)
            nxt.straighten()
        if isinstance(prev, Line):
            prev.straighten()
        if isinstance(nxt, Line):
            nxt.straighten()

    def _join_from(self, index: int) -> None:
        if self.segments:
            first, last = self.segments[0], self.segments[-1]
            if isinstance(first, Hairpin):
                first.entry_curvature = 0.0
            if isinstance(last, Hairpin) and last.pinned_end is None:
                last.exit_curvature = 0.0
        for i in range(max(index, 0), len(self.segments) - 1):
            self._join(i)

    def enforce_g1(self, previous_pose: tuple[float, float, float] | None = None) -> None:
        """Snap the first segment to the prior pose (optional) and match every internal join."""
        if self.snap_to_previous and previous_pose is not None:
            self._snap_start_from_pose(previous_pose)
        self._join_from(0)

    def enforce_g1_after_edit(
        self,
        segment_index: int,
        point_index: int | None,
        previous_pose: tuple[float, float, float] | None = None,
    ) -> None:
        """Propagate joins after editing a control point (or a hairpin's settings) of one segment."""
        if not self.segments:
            return
        edited = self.segments[segment_index]

        if (
            segment_index == 0
            and isinstance(edited, Curve)
            and previous_pose is not None
            and point_index in (0, 1)
        ):
            if point_index == 0 and self.snap_to_previous:
                self._snap_start_from_pose(previous_pose)
            elif point_index == 1 and self.g1_continuity and self.snap_to_previous:
                # Keep P0 on the prior pose; project P1 onto the pose heading.
                # Reversed: geometric tangent opposes robot heading.
                x, y, heading_deg = previous_pose
                join = clamp_field_point(x, y)
                edited.points[0] = join
                ux, uy = _heading_unit(heading_deg)
                if edited.reversed:
                    ux, uy = -ux, -uy
                dragged = edited.points[1]
                handle_len = max(
                    _DEFAULT_HANDLE_IN * 0.25,
                    (dragged[0] - join[0]) * ux + (dragged[1] - join[1]) * uy,
                )
                edited.points[1] = clamp_field_point(join[0] + ux * handle_len, join[1] + uy * handle_len)
            self._join_from(0)
            return

        if isinstance(edited, Curve) and point_index in (0, 1) and segment_index > 0:
            prev = self.segments[segment_index - 1]
            if isinstance(prev, Hairpin):
                # Dragging the curve's start moves the hairpin end; the curve itself stays put.
                prev.pin_to(edited.start_pose())
                prev.exit_curvature = edited.start_curvature()
            elif self.g1_continuity:
                apply_g1_backward(prev, edited)
        elif isinstance(edited, Line) and point_index == 3 and segment_index > 0 and self.g1_continuity:
            prev = self.segments[segment_index - 1]
            if isinstance(prev, Curve):
                apply_g1_backward(prev, edited)
        if isinstance(edited, Line):
            edited.straighten()
        self._join_from(segment_index)

    def __repr__(self) -> str:
        return f"Motion(segments={len(self.segments)}, g1={self.g1_continuity})"
