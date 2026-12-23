"""Anchor path for an optimized motion: start, interior anchors, and end."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, degrees, hypot, radians, sin

from model.motion import clamp_field_coord, clamp_field_point


def wrap_deg(delta: float) -> float:
    return (delta + 180.0) % 360.0 - 180.0


def average_heading(before: float, after: float) -> float:
    """Heading halfway along the short turn from ``before`` to ``after``."""
    return before + 0.5 * wrap_deg(after - before)


def heading_toward(x0: float, y0: float, x1: float, y1: float, fallback: float = 0.0) -> float:
    dx, dy = x1 - x0, y1 - y0
    if hypot(dx, dy) < 1e-9:
        return fallback
    return degrees(atan2(dy, dx))


@dataclass
class Anchor:
    x: float
    y: float
    heading: float = 0.0
    speed: float = 0.0
    constrain_x: bool = True
    constrain_y: bool = True
    constrain_heading: bool = True
    constrain_speed: bool = False

    def point(self) -> tuple[float, float]:
        return (self.x, self.y)

    def pose(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.heading)

    def copy(self) -> "Anchor":
        return Anchor(
            self.x,
            self.y,
            self.heading,
            self.speed,
            self.constrain_x,
            self.constrain_y,
            self.constrain_heading,
            self.constrain_speed,
        )


def start_anchor(pose: tuple[float, float, float] | None) -> Anchor:
    if pose is None:
        x, y, heading = 22.0, 22.0, 0.0
    else:
        x, y, heading = pose
    x, y = clamp_field_point(x, y)
    return Anchor(x, y, heading, 0.0, True, True, True, False)


def end_anchor(start: Anchor, distance: float = 24.0) -> Anchor:
    h = radians(start.heading)
    x, y = clamp_field_point(start.x + cos(h) * distance, start.y + sin(h) * distance)
    heading = heading_toward(start.x, start.y, x, y, start.heading)
    return Anchor(x, y, heading, 0.0, True, True, False, False)


def interior_anchor(x: float, y: float, before: Anchor, after: Anchor) -> Anchor:
    x, y = clamp_field_point(x, y)
    return Anchor(
        x,
        y,
        average_heading(before.heading, after.heading),
        0.0,
        True,
        True,
        True,
        False,
    )


@dataclass
class OptimizedPath:
    """Ordered anchors plus the last successful solve, if any."""

    anchors: list[Anchor] = field(default_factory=list)
    profile: list[dict] | None = None
    time: float = 0.0
    solved: bool = False
    solve_message: str = ""

    def __post_init__(self) -> None:
        if len(self.anchors) < 2:
            start = start_anchor(None)
            self.anchors = [start, end_anchor(start)]
        self._lock_ends()

    def _lock_ends(self) -> None:
        start, end = self.anchors[0], self.anchors[-1]
        start.constrain_x = True
        start.constrain_y = True
        start.constrain_heading = True
        end.constrain_x = True
        end.constrain_y = True

    def polyline_length(self) -> float:
        total = 0.0
        for a, b in zip(self.anchors, self.anchors[1:]):
            total += hypot(b.x - a.x, b.y - a.y)
        return total

    def mark_unsolved(self) -> None:
        self.solved = False
        self.profile = None
        self.time = 0.0
        self.solve_message = ""

    def snap_start(self, pose: tuple[float, float, float] | None) -> None:
        if pose is None:
            return
        start = self.anchors[0]
        x, y, heading = pose
        x, y = clamp_field_point(x, y)
        if (
            abs(start.x - x) > 1e-9
            or abs(start.y - y) > 1e-9
            or abs(wrap_deg(start.heading - heading)) > 1e-9
        ):
            start.x, start.y, start.heading = x, y, heading
            self.mark_unsolved()
        else:
            start.x, start.y, start.heading = x, y, heading
        self._lock_ends()

    def end_pose(self) -> tuple[float, float, float]:
        if self.solved and self.profile:
            x, y, theta = self.profile[-1]["p"]
            return (float(x), float(y), degrees(float(theta)))
        end = self.anchors[-1]
        return end.pose()

    def display_points(self) -> list[tuple[float, float]]:
        if self.solved and self.profile:
            return [(float(s["p"][0]), float(s["p"][1])) for s in self.profile]
        return [a.point() for a in self.anchors]

    def hit_points(self) -> list[tuple[float, float]]:
        """Points along the drawn path, dense enough to click a red segment."""
        if self.solved and self.profile:
            return self.display_points()
        points: list[tuple[float, float]] = []
        for a, b in zip(self.anchors, self.anchors[1:]):
            steps = max(1, int(hypot(b.x - a.x, b.y - a.y)))
            for i in range(steps):
                t = i / steps
                points.append((a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t))
        points.append(self.anchors[-1].point())
        return points

    def insert_anchor(self, index: int, anchor: Anchor) -> None:
        index = min(max(index, 1), len(self.anchors) - 1)
        self.anchors.insert(index, anchor)
        self.mark_unsolved()

    def add_anchor_before_end(self) -> Anchor:
        before, after = self.anchors[-2], self.anchors[-1]
        anchor = interior_anchor(0.5 * (before.x + after.x), 0.5 * (before.y + after.y), before, after)
        self.insert_anchor(len(self.anchors) - 1, anchor)
        return anchor

    def delete_anchor(self, index: int) -> bool:
        if len(self.anchors) <= 2 or index <= 0 or index >= len(self.anchors) - 1:
            return False
        self.anchors.pop(index)
        self.mark_unsolved()
        return True

    def move_anchor(self, old_index: int, new_index: int) -> bool:
        last = len(self.anchors) - 1
        if old_index <= 0 or old_index >= last:
            return False
        new_index = min(max(new_index, 1), last - 1)
        if new_index == old_index:
            return False
        anchor = self.anchors.pop(old_index)
        self.anchors.insert(new_index, anchor)
        self.mark_unsolved()
        return True

    def set_anchor_xy(self, index: int, x: float, y: float) -> None:
        if index <= 0:
            return
        anchor = self.anchors[index]
        x, y = clamp_field_coord(x), clamp_field_coord(y)
        if abs(anchor.x - x) > 1e-12 or abs(anchor.y - y) > 1e-12:
            anchor.x, anchor.y = x, y
            self.mark_unsolved()

    def nearest_insert(self, x: float, y: float) -> tuple[int, float, float]:
        """Index to insert at, and the closest point on the polyline."""
        best_i, best_d2, best_p = 1, float("inf"), (x, y)
        for i, (a, b) in enumerate(zip(self.anchors, self.anchors[1:])):
            px, py = _project(x, y, a.x, a.y, b.x, b.y)
            d2 = (px - x) ** 2 + (py - y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_i = i + 1
                best_p = (px, py)
        return best_i, best_p[0], best_p[1]


def _project(x: float, y: float, x0: float, y0: float, x1: float, y1: float) -> tuple[float, float]:
    dx, dy = x1 - x0, y1 - y0
    length2 = dx * dx + dy * dy
    if length2 < 1e-12:
        return (x0, y0)
    t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / length2))
    return (x0 + t * dx, y0 + t * dy)
