"""Simulate playback for the action list: play / scrub the routine timeline."""

import flet as ft

from model.playback import build_routine_timeline
from ui.action_items import MotionAction, is_driven_motion
from ui.widgets import is_mounted


class SimulateMixin:
    def stop_playback(self):
        self._playing = False
        self._playback_task = None
        self._play_end_ms = None
        self._sync_play_buttons()

    def _selection_windows(self) -> list[tuple[float, float]]:
        """Timeline windows of the selected segments, else of the selected motions."""
        if self._selected_segment is not None:
            motion = self._selected_segment[0]
            span = self._timeline.span_of(motion)
            if span is None:
                return []
            segment_spans = motion.motion.segment_spans
            windows = [
                (span[0] + segment_spans[i][0], min(span[1], span[0] + segment_spans[i][1]))
                for i in self._multi_segments
                if i < len(segment_spans)
            ]
            return windows or [span]
        return [
            span
            for a in self._multi
            if is_driven_motion(a) and (span := self._timeline.span_of(a)) is not None
        ]

    def _selection_span(self) -> tuple[float, float] | None:
        windows = self._selection_windows()
        if not windows:
            return None
        return (min(w[0] for w in windows), max(w[1] for w in windows))

    def emit_charts(self):
        if self.on_charts is not None:
            self.on_charts(self._timeline, self._play_time_ms, self._selection_windows())

    def _sync_play_buttons(self):
        selection_window = self._playing and self._play_end_ms is not None
        routine_playing = self._playing and not selection_window
        self._play_button.icon = ft.Icons.PAUSE if routine_playing else ft.Icons.PLAY_ARROW
        self._play_button.tooltip = "Pause" if routine_playing else "Play routine"
        self._play_selection_button.icon = ft.Icons.PAUSE if selection_window else ft.Icons.PLAY_ARROW
        if selection_window:
            tooltip = "Pause"
        elif self._selected_segment is not None:
            tooltip = "Play selected segments" if len(self._multi_segments) > 1 else "Play selected segment"
        elif len(self._multi) > 1:
            tooltip = "Play selection"
        else:
            tooltip = "Play selected motion"
        self._play_selection_button.tooltip = tooltip
        self._play_selection_button.visible = any(is_driven_motion(a) for a in self._multi)
        self._play_selection_button.disabled = self._selection_span() is None
        for button in (self._play_button, self._play_selection_button):
            if is_mounted(button):
                button.update()

    def _format_time(self, ms: float) -> str:
        return f"{ms / 1000.0:.2f} s"

    def _refresh_timeline(self, *, emit_pose: bool = True):
        was_playing = self._playing
        if was_playing:
            self.stop_playback()

        self._timeline = build_routine_timeline(self.actions)
        duration = max(self._timeline.duration_ms, 1.0)
        self._play_time_ms = min(self._play_time_ms, self._timeline.duration_ms)
        self._time_slider.max = duration
        self._time_slider.value = self._play_time_ms
        self._time_slider.disabled = self._timeline.duration_ms <= 0
        self._play_button.disabled = self._timeline.duration_ms <= 0
        self._time_label.value = self._format_time(self._play_time_ms)
        self._duration_label.value = f"/ {self._format_time(self._timeline.duration_ms)}"

        if is_mounted(self._time_slider):
            self._time_slider.update()
        if is_mounted(self._time_label):
            self._time_label.update()
        if is_mounted(self._duration_label):
            self._duration_label.update()
        self._sync_play_buttons()

        if emit_pose:
            self._emit_playback_pose()
        self.emit_charts()

    def _emit_playback_pose(self):
        if self.on_playback_pose is not None:
            if self._timeline.duration_ms <= 0:
                self.on_playback_pose(None)
            elif not self._playing and self._play_time_ms <= 0 and not self._slider_dragging:
                # At t=0 while idle, let the canvas use the editable start pose.
                self.on_playback_pose(None)
            else:
                self.on_playback_pose(self._timeline.pose_at(self._play_time_ms))
        self._emit_capture_overlay()

    def _on_desired_toggle(self, e):
        self._show_desired = bool(e.control.value)
        if self.on_pose_visibility is not None:
            self.on_pose_visibility(desired=self._show_desired)

    def _on_actual_toggle(self, e):
        want = bool(e.control.value)
        if want and self.on_ensure_capture is not None:
            err = self.on_ensure_capture()
            if err:
                self._show_actual = False
                e.control.value = False
                if is_mounted(e.control):
                    e.control.update()
                self._toast(err)
                return
        self._show_actual = want
        if self.on_pose_visibility is not None:
            self.on_pose_visibility(actual=self._show_actual)
        self._emit_capture_overlay()

    def _emit_capture_overlay(self):
        if self.on_simulate_capture is None:
            return
        if not self._show_actual:
            self.on_simulate_capture(None)
            return
        self.on_simulate_capture(self._play_time_ms)

    def sync_pose_visibility(self, desired: bool, actual: bool):
        """Match shared Desired/Actual toggles from Visualize / other routines."""
        self._show_desired = bool(desired)
        self._show_actual = bool(actual)
        self._desired_switch.value = self._show_desired
        self._actual_switch.value = self._show_actual
        if is_mounted(self._desired_switch):
            self._desired_switch.update()
        if is_mounted(self._actual_switch):
            self._actual_switch.update()

    def refresh_capture_overlay(self):
        """Re-push overlay after leaving Visualize or switching routines."""
        if self._show_actual and self.on_ensure_capture is not None:
            err = self.on_ensure_capture()
            if err:
                # Capture not available yet — hide overlay quietly; keep toggle on
                # so a later Visualize Load / retry can show it.
                if self.on_simulate_capture is not None:
                    self.on_simulate_capture(None)
                return
        self._emit_capture_overlay()

    def _seek(self, t_ms: float, *, update_chrome: bool = True):
        duration = self._timeline.duration_ms
        self._play_time_ms = max(0.0, min(float(t_ms), duration))
        # Canvas pose every seek; slider/label are optional (expensive in Flet).
        self._emit_playback_pose()
        self.emit_charts()
        if update_chrome:
            self._sync_playback_chrome()

    def _sync_playback_chrome(self):
        self._time_label.value = self._format_time(self._play_time_ms)
        self._time_slider.value = self._play_time_ms
        if is_mounted(self._time_label):
            self._time_label.update()
        if is_mounted(self._time_slider):
            self._time_slider.update()

    def _on_slider_drag_start(self, e):
        self._slider_dragging = True
        if self._playing:
            self.stop_playback()

    def _on_slider_drag_end(self, e):
        self._slider_dragging = False
        self._seek(float(e.control.value or 0), update_chrome=True)

    def _on_slider_change(self, e):
        self._seek(float(e.control.value or 0), update_chrome=False)
        self._time_label.value = self._format_time(self._play_time_ms)
        if is_mounted(self._time_label):
            self._time_label.update()

    def _toggle_playback(self, e):
        if self._timeline.duration_ms <= 0:
            return
        if self._playing:
            was_routine = self._play_end_ms is None
            self.stop_playback()
            self._sync_playback_chrome()
            if was_routine:
                return
        if self._play_time_ms >= self._timeline.duration_ms:
            self._seek(0.0, update_chrome=True)
        self._start_playback(end_ms=None)

    def _toggle_selection_playback(self, e):
        span = self._selection_span()
        if span is None:
            return
        if self._playing:
            was_selection = self._play_end_ms is not None
            self.stop_playback()
            self._sync_playback_chrome()
            if was_selection:
                return
        start, end = span
        # Resume inside the motion; otherwise restart it from the beginning.
        if not (start <= self._play_time_ms < end):
            self._seek(start, update_chrome=True)
        self._start_playback(end_ms=end)

    def _start_playback(self, *, end_ms: float | None):
        self._playing = True
        self._play_end_ms = end_ms
        self._sync_play_buttons()
        self._playback_task = self.page.run_task(self._playback_loop)

    async def _playback_loop(self):
        import asyncio
        import time

        last = time.monotonic()
        last_chrome = last
        while self._playing:
            # Target ~60fps for the robot; chrome (slider) updates much less often.
            await asyncio.sleep(1 / 60)
            now = time.monotonic()
            dt_ms = (now - last) * 1000.0
            last = now
            nxt = self._play_time_ms + dt_ms
            end = self._timeline.duration_ms
            if self._play_end_ms is not None:
                end = min(end, self._play_end_ms)
            if nxt >= end:
                self._seek(end, update_chrome=True)
                self.stop_playback()
                break
            # Canvas every frame; slider/label ~12Hz to avoid Flet UI hitching.
            update_chrome = (now - last_chrome) >= (1 / 12)
            if update_chrome:
                last_chrome = now
            self._seek(nxt, update_chrome=update_chrome)
