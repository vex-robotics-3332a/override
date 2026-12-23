"""Visualize tab: replay a pose capture against the routine's planned path."""

import flet as ft

from model.capture import load_pose_capture
from model.playback import build_routine_timeline
from theme import title_text
from ui.modes import MODE_ACTIONS, MODE_VISUALIZE
from ui.widgets import is_mounted


class VisualizePanel:
    def _sync_viz_visibility_switches(self):
        self._viz_desired_switch.value = self.show_desired
        self._viz_actual_switch.value = self.show_actual
        if is_mounted(self._viz_desired_switch):
            self._viz_desired_switch.update()
        if is_mounted(self._viz_actual_switch):
            self._viz_actual_switch.update()

    def _on_viz_desired_toggle(self, e):
        self.show_desired = bool(e.control.value)
        self._push_pose_visibility()
        self._sync_action_visibility_switches()

    def _on_viz_actual_toggle(self, e):
        self.show_actual = bool(e.control.value)
        self._push_pose_visibility()
        self._sync_action_visibility_switches()
        if self.mode == MODE_ACTIONS:
            self.action_list.refresh_capture_overlay()

    def _visualize_panel(self) -> ft.Control:
        return ft.Container(
            expand=True,
            padding=16,
            border_radius=12,
            bgcolor=ft.Colors.SURFACE_CONTAINER,
            border=ft.Border.all(1, ft.Colors.OUTLINE_VARIANT),
            content=ft.Column(
                spacing=12,
                expand=True,
                controls=[
                    title_text("Visualize", size=22),
                    ft.Divider(height=1),
                    ft.Text(
                        "CSV format: timestamp,x,y,heading (ms, inches, degrees).",
                        size=12,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    self._visualize_path_field,
                    ft.Row(
                        spacing=8,
                        controls=[
                            self._viz_load_button,
                            ft.OutlinedButton("Clear", on_click=self._viz_clear),
                        ],
                    ),
                    self._viz_status,
                    ft.Row(
                        spacing=8,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                        controls=[
                            self._viz_desired_switch,
                            self._viz_actual_switch,
                        ],
                    ),
                    ft.Container(
                        padding=ft.Padding.symmetric(horizontal=4, vertical=8),
                        border_radius=10,
                        bgcolor=ft.Colors.SURFACE_CONTAINER_HIGHEST,
                        content=ft.Column(
                            spacing=4,
                            tight=True,
                            controls=[
                                ft.Row(
                                    spacing=4,
                                    vertical_alignment=ft.CrossAxisAlignment.CENTER,
                                    controls=[
                                        self._viz_play_button,
                                        self._viz_time_label,
                                        self._viz_duration_label,
                                    ],
                                ),
                                self._viz_time_slider,
                            ],
                        ),
                    ),
                ],
            ),
        )

    def _on_visualize_path_change(self, e):
        self.visualize_path = e.control.value or ""

    def _viz_format_time(self, ms: float) -> str:
        return f"{ms / 1000.0:.2f} s"

    def _viz_duration_ms(self) -> float:
        actual = self._capture_timeline.duration_ms if self._capture_timeline else 0.0
        desired = self._desired_timeline.duration_ms if self._desired_timeline else 0.0
        return max(actual, desired, 0.0)

    def _viz_leave(self):
        self._viz_stop_playback()
        self._viz_emit_clear()

    def _viz_clear(self, e=None):
        self._viz_stop_playback()
        self._capture_timeline = None
        self._capture_path = []
        self._desired_timeline = None
        self._viz_loaded = False
        self._viz_play_time_ms = 0.0
        self._viz_status.value = "Load a pose_capture CSV to compare desired vs actual."
        self._viz_status.color = ft.Colors.ON_SURFACE_VARIANT
        self._viz_sync_chrome(disabled=True)
        self._viz_emit_clear()
        if is_mounted(self._viz_status):
            self._viz_status.update()

    def _viz_emit_clear(self):
        if self.on_visualize_frame is not None:
            self.on_visualize_frame(None)

    def _viz_load_capture(self, e=None):
        self._viz_stop_playback()
        path = (self.visualize_path or "").strip()
        self.visualize_path = path
        self._visualize_path_field.value = path

        result = load_pose_capture(path)
        if not result.ok:
            self._capture_timeline = None
            self._capture_path = []
            self._desired_timeline = None
            self._viz_loaded = False
            self._viz_play_time_ms = 0.0
            detail = result.error
            if result.warnings:
                detail = f"{detail} ({result.warnings[0]})"
            self._viz_status.value = detail
            self._viz_status.color = ft.Colors.ERROR
            self._viz_sync_chrome(disabled=True)
            if self.mode == MODE_VISUALIZE:
                self._viz_emit_clear()
            if is_mounted(self._visualize_path_field):
                self._visualize_path_field.update()
            if is_mounted(self._viz_status):
                self._viz_status.update()
            return

        self._capture_timeline = result.timeline
        self._capture_path = list(result.path_points)
        self._viz_refresh_desired()
        self._viz_loaded = True
        self._viz_play_time_ms = 0.0

        warn = ""
        if result.warnings:
            warn = f" — {result.warnings[0]}"
        desired_ms = self._desired_timeline.duration_ms if self._desired_timeline else 0.0
        self._viz_status.value = (
            f"Loaded {result.sample_count} samples "
            f"({self._viz_format_time(self._capture_timeline.duration_ms)} actual, "
            f"{self._viz_format_time(desired_ms)} desired)"
            f"{warn}"
        )
        self._viz_status.color = (
            ft.Colors.AMBER_400 if result.warnings else ft.Colors.ON_SURFACE_VARIANT
        )
        self._viz_sync_chrome(disabled=False)
        # Only push Visualize-mode frames when that tab is active. Actions
        # Actual overlay reuses this loader and must not lock the field.
        if self.mode == MODE_VISUALIZE:
            self._viz_emit_frame()
        if is_mounted(self._visualize_path_field):
            self._visualize_path_field.update()
        if is_mounted(self._viz_status):
            self._viz_status.update()

    def _viz_sync_chrome(self, *, disabled: bool | None = None):
        duration = max(self._viz_duration_ms(), 1.0)
        if disabled is None:
            disabled = not self._viz_loaded or self._viz_duration_ms() <= 0
        self._viz_play_time_ms = min(self._viz_play_time_ms, self._viz_duration_ms())
        self._viz_time_slider.max = duration
        self._viz_time_slider.value = self._viz_play_time_ms
        self._viz_time_slider.disabled = disabled
        self._viz_play_button.disabled = disabled
        self._viz_time_label.value = self._viz_format_time(self._viz_play_time_ms)
        self._viz_duration_label.value = f"/ {self._viz_format_time(self._viz_duration_ms())}"
        if is_mounted(self._viz_time_slider):
            self._viz_time_slider.update()
        if is_mounted(self._viz_time_label):
            self._viz_time_label.update()
        if is_mounted(self._viz_duration_label):
            self._viz_duration_label.update()
        if is_mounted(self._viz_play_button):
            self._viz_play_button.update()

    def _viz_emit_frame(self):
        if self.on_visualize_frame is None or not self._viz_loaded:
            return
        t = self._viz_play_time_ms
        desired = self._desired_timeline.pose_at(t) if self._desired_timeline else None
        actual = self._capture_timeline.pose_at(t) if self._capture_timeline else None
        self.on_visualize_frame(
            {
                "desired": desired,
                "actual": actual,
                "path": self._capture_path,
            }
        )

    def _viz_refresh_desired(self):
        self._desired_timeline = build_routine_timeline(self.action_list.actions)

    def _viz_seek(self, t_ms: float, *, update_chrome: bool = True):
        duration = self._viz_duration_ms()
        self._viz_play_time_ms = max(0.0, min(float(t_ms), duration))
        self._viz_emit_frame()
        if update_chrome:
            self._viz_time_label.value = self._viz_format_time(self._viz_play_time_ms)
            self._viz_time_slider.value = self._viz_play_time_ms
            if is_mounted(self._viz_time_label):
                self._viz_time_label.update()
            if is_mounted(self._viz_time_slider):
                self._viz_time_slider.update()

    def _viz_stop_playback(self):
        self._viz_playing = False
        self._viz_playback_task = None
        self._viz_play_button.icon = ft.Icons.PLAY_ARROW
        self._viz_play_button.tooltip = "Play"
        if is_mounted(self._viz_play_button):
            self._viz_play_button.update()

    def _viz_on_slider_drag_start(self, e):
        self._viz_slider_dragging = True
        if self._viz_playing:
            self._viz_stop_playback()

    def _viz_on_slider_drag_end(self, e):
        self._viz_slider_dragging = False
        self._viz_seek(float(e.control.value or 0), update_chrome=True)

    def _viz_on_slider_change(self, e):
        self._viz_seek(float(e.control.value or 0), update_chrome=False)
        self._viz_time_label.value = self._viz_format_time(self._viz_play_time_ms)
        if is_mounted(self._viz_time_label):
            self._viz_time_label.update()

    def _viz_toggle_playback(self, e):
        if not self._viz_loaded or self._viz_duration_ms() <= 0:
            return
        # Refresh desired from the currently selected routine before playing.
        self._viz_refresh_desired()
        self._viz_sync_chrome(disabled=False)
        if self._viz_playing:
            self._viz_stop_playback()
            self._viz_seek(self._viz_play_time_ms, update_chrome=True)
            return
        if self._viz_play_time_ms >= self._viz_duration_ms():
            self._viz_seek(0.0, update_chrome=True)
        self._viz_playing = True
        self._viz_play_button.icon = ft.Icons.PAUSE
        self._viz_play_button.tooltip = "Pause"
        if is_mounted(self._viz_play_button):
            self._viz_play_button.update()
        self._viz_playback_task = self.page.run_task(self._viz_playback_loop)

    async def _viz_playback_loop(self):
        import asyncio
        import time

        last = time.monotonic()
        last_chrome = last
        while self._viz_playing:
            await asyncio.sleep(1 / 60)
            now = time.monotonic()
            dt_ms = (now - last) * 1000.0
            last = now
            nxt = self._viz_play_time_ms + dt_ms
            if nxt >= self._viz_duration_ms():
                self._viz_seek(self._viz_duration_ms(), update_chrome=True)
                self._viz_stop_playback()
                break
            update_chrome = (now - last_chrome) >= (1 / 12)
            if update_chrome:
                last_chrome = now
            self._viz_seek(nxt, update_chrome=update_chrome)
