"""Chassis velocity charts under the field: linear (in/s) and angular (rad/s) against time."""

from __future__ import annotations

import time
from dataclasses import dataclass
from math import ceil

import flet as ft
import flet.canvas as cv

from model.playback import Timeline, TimedSample
from model.robot import get_robot_specs
from theme import BLUE, BORDER, MONO_FONT, MUTED, RED_LIGHT, TEXT, caption, panel, value_text
from ui.widgets import is_mounted

PLOT_HEIGHT = 74
DOT_SPACING_PX = 12.0
AXIS_INSET_PX = 1.0
FOLLOW_REDRAW_INTERVAL_S = 1 / 24
MIN_ANGULAR_RANGE = 1.0
RANGE_HEADROOM = 1.1

WINDOW_10S = "10 s"
WINDOW_20S = "20 s"
WINDOW_FULL = "Full"
WINDOW_SPANS_MS = {WINDOW_10S: 10_000.0, WINDOW_20S: 20_000.0, WINDOW_FULL: None}


@dataclass(frozen=True)
class Series:
    label: str
    unit: str
    color: str
    field: str


LINEAR = Series("Linear", "in/s", BLUE, "lv")
ANGULAR = Series("Angular", "rad/s", RED_LIGHT, "av")


def _format_seconds(ms: float) -> str:
    return f"{ms / 1000.0:.1f} s"


class Plot:
    """One series: dot grid, white axes, the value line and a playhead."""

    def __init__(self, series: Series):
        self.series = series
        self.width = 0.0
        self.height = float(PLOT_HEIGHT)
        self.on_resize = None
        self.value = value_text("0.00", size=12, color=series.color)
        self._canvas = cv.Canvas(left=0, top=0, right=0, bottom=0, on_resize=self._handle_resize)
        self._playhead = cv.Canvas(left=0, top=0, right=0, bottom=0)
        self.control = ft.Column(
            spacing=4,
            tight=True,
            controls=[
                ft.Row(
                    spacing=6,
                    vertical_alignment=ft.CrossAxisAlignment.CENTER,
                    controls=[
                        ft.Container(width=8, height=2, bgcolor=series.color, border_radius=1),
                        caption(series.label),
                        ft.Text(series.unit, size=10, color=MUTED),
                        ft.Container(expand=True),
                        self.value,
                    ],
                ),
                ft.Container(
                    height=PLOT_HEIGHT,
                    clip_behavior=ft.ClipBehavior.HARD_EDGE,
                    content=ft.Stack(controls=[self._canvas, self._playhead]),
                ),
            ],
        )

    def _handle_resize(self, e: cv.CanvasResizeEvent):
        self.width, self.height = float(e.width), float(e.height)
        if self.on_resize is not None:
            self.on_resize()

    def _x(self, t: float, t0: float, t1: float) -> float:
        return AXIS_INSET_PX + (t - t0) / max(t1 - t0, 1e-9) * (self.width - 2 * AXIS_INSET_PX)

    def _y(self, value: float, value_range: float) -> float:
        middle = self.height / 2.0
        return middle - value / value_range * (middle - 4.0)

    def _dot_grid(self) -> cv.Points:
        columns = int(self.width // DOT_SPACING_PX)
        rows = int(self.height // DOT_SPACING_PX)
        x_pad = (self.width - columns * DOT_SPACING_PX) / 2.0
        y_pad = (self.height - rows * DOT_SPACING_PX) / 2.0
        points = [
            ft.Offset(x_pad + i * DOT_SPACING_PX, y_pad + j * DOT_SPACING_PX)
            for i in range(columns + 1)
            for j in range(rows + 1)
        ]
        return cv.Points(
            points=points,
            point_mode=cv.PointMode.POINTS,
            paint=ft.Paint(
                stroke_width=1.6,
                stroke_cap=ft.StrokeCap.ROUND,
                color=ft.Colors.with_opacity(0.22, ft.Colors.WHITE),
            ),
        )

    def draw(self, pieces: list[list[TimedSample]], t0: float, t1: float, value_range: float):
        if self.width <= 0:
            return
        axis = ft.Paint(stroke_width=1, color=ft.Colors.with_opacity(0.9, TEXT))
        zero_y = self._y(0.0, value_range)
        shapes = [
            self._dot_grid(),
            cv.Line(AXIS_INSET_PX, 0, AXIS_INSET_PX, self.height, paint=axis),
            cv.Line(0, zero_y, self.width, zero_y, paint=axis),
            cv.Text(
                6,
                2,
                f"{value_range:.0f}" if value_range >= 10 else f"{value_range:.1f}",
                style=ft.TextStyle(size=9, color=MUTED, font_family=MONO_FONT),
            ),
        ]
        line = ft.Paint(
            stroke_width=2,
            style=ft.PaintingStyle.STROKE,
            color=self.series.color,
            stroke_join=ft.StrokeJoin.ROUND,
            stroke_cap=ft.StrokeCap.ROUND,
        )
        max_points = max(int(self.width), 2)
        for samples in pieces:
            if len(samples) < 2:
                continue
            step = max(1, ceil(len(samples) / max_points))
            picked = samples[::step]
            if picked[-1] is not samples[-1]:
                picked.append(samples[-1])
            points = [
                (self._x(s.t, t0, t1), self._y(getattr(s, self.series.field), value_range)) for s in picked
            ]
            elements = [cv.Path.MoveTo(*points[0]), *(cv.Path.LineTo(*p) for p in points[1:])]
            shapes.append(cv.Path(elements, paint=line))
        self._canvas.shapes = shapes
        if is_mounted(self._canvas):
            self._canvas.update()

    def draw_playhead(self, t: float | None, value: float, t0: float, t1: float, value_range: float):
        self.value.value = f"{value:.2f}"
        shapes = []
        if t is not None and self.width > 0 and t0 <= t <= t1:
            x = self._x(t, t0, t1)
            y = self._y(value, value_range)
            shapes = [
                cv.Line(x, 0, x, self.height, paint=ft.Paint(stroke_width=1, color=ft.Colors.with_opacity(0.55, TEXT))),
                cv.Circle(x, y, 4, paint=ft.Paint(style=ft.PaintingStyle.FILL, color=self.series.color)),
                cv.Circle(x, y, 4, paint=ft.Paint(style=ft.PaintingStyle.STROKE, stroke_width=1.5, color=TEXT)),
            ]
        self._playhead.shapes = shapes
        for control in (self._playhead, self.value):
            if is_mounted(control):
                control.update()


class VelocityCharts:
    """Linear and angular chassis velocity over a time window that can follow the playhead."""

    def __init__(self):
        self.timeline = Timeline()
        self.play_time_ms = 0.0
        self.selection: list[tuple[float, float]] = []
        self.window_mode = WINDOW_FULL
        self._drawn_key = None
        self._drawn_range = (0.0, 1.0)
        self._last_follow_draw = 0.0
        self._ranges = {LINEAR.field: 1.0, ANGULAR.field: 1.0}

        self.plots = [Plot(LINEAR), Plot(ANGULAR)]
        for plot in self.plots:
            plot.on_resize = self._redraw
        self._chips = ft.Row(spacing=2)
        self._start_label = value_text("0.0 s", size=10, color=MUTED)
        self._end_label = value_text("0.0 s", size=10, color=MUTED)
        self._scope_label = ft.Text("", size=10, color=MUTED)
        self._sync_chips()

        # Hidden until the field reports its width, which the charts then match.
        self.control = ft.Container(
            visible=False,
            padding=ft.Padding.only(left=24, right=24, bottom=12),
            content=panel(
                padding=ft.Padding.only(left=12, top=8, right=12, bottom=8),
                content=ft.Column(
                    spacing=6,
                    tight=True,
                    controls=[
                        ft.Row(
                            spacing=8,
                            vertical_alignment=ft.CrossAxisAlignment.CENTER,
                            controls=[
                                caption("Chassis velocity"),
                                self._scope_label,
                                ft.Container(expand=True),
                                ft.Container(
                                    padding=2,
                                    border_radius=999,
                                    border=ft.Border.all(1, BORDER),
                                    content=self._chips,
                                ),
                            ],
                        ),
                        *(plot.control for plot in self.plots),
                        ft.Row(controls=[self._start_label, ft.Container(expand=True), self._end_label]),
                    ],
                ),
            ),
        )

    def set_width(self, width: float):
        self.control.width = width
        self.control.visible = width > 0
        if is_mounted(self.control):
            self.control.update()

    def show(self, timeline: Timeline, play_time_ms: float, selection: list[tuple[float, float]] | None):
        selection = list(selection or [])
        if timeline is not self.timeline:
            self.timeline = timeline
            self._ranges = self._value_ranges(timeline)
        self.selection = selection
        self.play_time_ms = play_time_ms
        self._redraw()

    def _value_ranges(self, timeline: Timeline) -> dict[str, float]:
        peak_linear = max((abs(s.lv) for s in timeline.samples), default=0.0)
        peak_angular = max((abs(s.av) for s in timeline.samples), default=0.0)
        return {
            LINEAR.field: max(get_robot_specs().max_speed, peak_linear * RANGE_HEADROOM, 1.0),
            ANGULAR.field: max(peak_angular * RANGE_HEADROOM, MIN_ANGULAR_RANGE),
        }

    def _domain(self) -> tuple[float, float]:
        if self.selection:
            return (min(a for a, _ in self.selection), max(b for _, b in self.selection))
        return (0.0, self.timeline.duration_ms)

    def _visible_range(self) -> tuple[float, float]:
        lo, hi = self._domain()
        span = WINDOW_SPANS_MS[self.window_mode]
        if span is None or hi - lo <= span:
            return (lo, max(hi, lo + 1.0))
        center = min(max(self.play_time_ms, lo), hi)
        t0 = min(max(center - span / 2.0, lo), hi - span)
        return (t0, t0 + span)

    def _pieces(self, t0: float, t1: float) -> list[list[TimedSample]]:
        windows = self.selection or [(0.0, self.timeline.duration_ms)]
        pieces = []
        for start, end in sorted(windows):
            a, b = max(start, t0), min(end, t1)
            if b > a:
                pieces.append(self.timeline.window(a, b))
        return pieces

    def _redraw(self):
        t0, t1 = self._visible_range()
        content_key = (
            id(self.timeline),
            tuple(self.selection),
            self.window_mode,
            tuple((p.width, p.height) for p in self.plots),
        )
        content_changed = content_key != self._drawn_key
        range_changed = (round(t0, 1), round(t1, 1)) != tuple(round(v, 1) for v in self._drawn_range)
        now = time.monotonic()
        # While the window follows the playhead, redraw the lines at a modest rate.
        if content_changed or (range_changed and now - self._last_follow_draw >= FOLLOW_REDRAW_INTERVAL_S):
            pieces = self._pieces(t0, t1)
            for plot in self.plots:
                plot.draw(pieces, t0, t1, self._ranges[plot.series.field])
            self._drawn_key = content_key
            self._drawn_range = (t0, t1)
            self._last_follow_draw = now
            self._start_label.value = _format_seconds(t0)
            self._end_label.value = _format_seconds(t1)
            self._scope_label.value = "· selection" if self.selection else ""
            for label in (self._start_label, self._end_label, self._scope_label):
                if is_mounted(label):
                    label.update()
        self._draw_playheads()

    def _draw_playheads(self):
        t0, t1 = self._drawn_range
        sample = self.timeline.sample_at(self.play_time_ms)
        in_selection = not self.selection or any(a <= self.play_time_ms <= b for a, b in self.selection)
        for plot in self.plots:
            value = getattr(sample, plot.series.field)
            plot.draw_playhead(
                self.play_time_ms if in_selection else None,
                value,
                t0,
                t1,
                self._ranges[plot.series.field],
            )

    def _set_window(self, mode: str):
        if mode == self.window_mode:
            return
        self.window_mode = mode
        self._sync_chips()
        self._redraw()

    def _sync_chips(self):
        def chip(mode: str) -> ft.Container:
            selected = mode == self.window_mode
            return ft.Container(
                padding=ft.Padding.symmetric(horizontal=10, vertical=3),
                border_radius=999,
                bgcolor=BLUE if selected else None,
                on_click=lambda e, m=mode: self._set_window(m),
                content=ft.Text(
                    mode,
                    size=11,
                    font_family=MONO_FONT,
                    color=ft.Colors.WHITE if selected else MUTED,
                ),
            )

        self._chips.controls = [chip(mode) for mode in WINDOW_SPANS_MS]
        if is_mounted(self._chips):
            self._chips.update()
