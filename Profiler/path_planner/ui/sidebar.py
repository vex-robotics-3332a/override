"""Right-hand panel: a top mode selector and the panel for the chosen mode."""

from pathlib import Path

import flet as ft

from model.playback import Timeline
from model.robot import get_robot_specs
from settings import get_code_root, get_field_background, get_robot_body_opacity, get_sd_card_path
from theme import BACKGROUND, BLUE, BORDER, MUTED, PANEL, TITLE_FONT, green_button, title_text
from ui.action_list import ActionList
from ui.modes import MODE_ACTIONS, MODE_ICONS, MODE_LABELS, MODE_ROUTINES, MODE_SETTINGS, MODE_VISUALIZE
from ui.robot_image import RobotImage, RobotImageEditor, load_robot_image
from ui.routines_panel import Routine, RoutinesPanel
from ui.settings_panel import SettingsPanel
from ui.visualize_panel import VisualizePanel
from ui.widgets import is_mounted, text_field


class Sidebar(RoutinesPanel, SettingsPanel, VisualizePanel):
    """Right-hand panel with a top mode selector and swapable content."""

    def __init__(self, page: ft.Page, on_scene_change=None):
        self.page = page
        self.on_scene_change = on_scene_change
        self.mode = MODE_ACTIONS
        self._modal: ft.Control | None = None
        self.robot_specs = get_robot_specs().copy()
        self._robot_draft = self.robot_specs.copy()
        self.robot_image: RobotImage | None = load_robot_image()
        self._robot_image_editor: RobotImageEditor | None = None
        self.body_opacity = get_robot_body_opacity()
        self.on_playback_pose = None
        self.on_charts = None
        self.on_visualize_frame = None
        self.on_capture_overlay = None
        self.on_pose_visibility = None
        self.on_field_background_change = None
        # Shared Desired / Actual layer toggles (Visualize + Actions Simulate).
        self.show_desired = True
        self.show_actual = True
        self.code_root = get_code_root()
        self.sd_card_path = get_sd_card_path()
        self.field_background = get_field_background()
        self._field_bg_row = ft.Row(spacing=8)
        # Visualize tab: capture CSV vs current routine desired timeline.
        default_capture = ""
        if self.sd_card_path.strip():
            default_capture = str(Path(self.sd_card_path).expanduser() / "pose_capture.txt")
        self.visualize_path = default_capture
        self._capture_timeline: Timeline | None = None
        self._capture_path: list[tuple[float, float]] = []
        self._desired_timeline: Timeline | None = None
        self._viz_play_time_ms = 0.0
        self._viz_playing = False
        self._viz_playback_task = None
        self._viz_slider_dragging = False
        self._viz_loaded = False

        self.routines: list[Routine] = []
        self.selected_routine_index = 0
        self._routine_counter = 1
        self._load_routines_from_disk()

        self._selector = ft.Row(
            spacing=2,
            controls=[self._make_mode_chip(mode) for mode in MODE_LABELS],
        )
        selector_bar = ft.Container(
            padding=4,
            border_radius=999,
            bgcolor=PANEL,
            border=ft.Border.all(1, BORDER),
            content=self._selector,
        )

        self._content_host = ft.Container(expand=True)
        self._routines_list = ft.Column(spacing=8, scroll=ft.ScrollMode.AUTO, expand=True)
        self._code_root_field = text_field(
            "Master path (robot code root)",
            self.code_root,
            self._on_code_root_change,
            on_blur=self._on_code_root_blur,
        )
        self._sd_card_field = text_field(
            "SD card path (motion profiles)",
            self.sd_card_path,
            self._on_sd_card_change,
            on_blur=self._on_sd_card_blur,
        )
        self._visualize_path_field = text_field(
            "Pose capture CSV",
            self.visualize_path,
            self._on_visualize_path_change,
        )
        self._viz_status = ft.Text(
            "Load a pose_capture CSV to compare desired vs actual.",
            size=12,
            color=ft.Colors.ON_SURFACE_VARIANT,
        )
        self._viz_play_button = ft.IconButton(
            icon=ft.Icons.PLAY_ARROW,
            tooltip="Play",
            disabled=True,
            on_click=self._viz_toggle_playback,
        )
        self._viz_time_label = ft.Text("0.00 s", size=12, width=56)
        self._viz_duration_label = ft.Text("/ 0.00 s", size=12, color=ft.Colors.ON_SURFACE_VARIANT)
        self._viz_time_slider = ft.Slider(
            min=0,
            max=1,
            value=0,
            disabled=True,
            on_change=self._viz_on_slider_change,
            on_change_start=self._viz_on_slider_drag_start,
            on_change_end=self._viz_on_slider_drag_end,
        )
        self._viz_load_button = green_button("Load", on_click=self._viz_load_capture)
        self._viz_desired_switch = ft.Switch(
            label="Desired",
            value=True,
            tooltip="Show the planned / simulated robot pose",
            on_change=self._on_viz_desired_toggle,
        )
        self._viz_actual_switch = ft.Switch(
            label="Actual",
            value=True,
            active_track_color=ft.Colors.ORANGE_400,
            tooltip="Show the captured robot pose and path",
            on_change=self._on_viz_actual_toggle,
        )

        self.control = ft.Container(
            expand=True,
            padding=ft.Padding.only(left=6, top=12, right=12, bottom=12),
            bgcolor=BACKGROUND,
            content=ft.Column(
                spacing=10,
                expand=True,
                controls=[
                    selector_bar,
                    self._content_host,
                ],
            ),
        )

        self._show_mode(MODE_ACTIONS, flush=False)

    @property
    def action_list(self) -> ActionList:
        return self.routines[self.selected_routine_index].action_list

    @property
    def selected_routine(self) -> Routine:
        return self.routines[self.selected_routine_index]

    def handle_keyboard(self, e: ft.KeyboardEvent) -> bool:
        if not self.routines:
            return False
        action_list = self.selected_routine.action_list
        if action_list is None:
            return False
        return action_list.handle_keyboard(e)

    def _make_mode_chip(self, mode: str) -> ft.Container:
        selected = mode == self.mode
        color = ft.Colors.WHITE if selected else MUTED
        return ft.Container(
            expand=True,
            padding=ft.Padding.symmetric(horizontal=8, vertical=8),
            border_radius=999,
            bgcolor=BLUE if selected else None,
            alignment=ft.Alignment(0, 0),
            animate=ft.Animation(150, ft.AnimationCurve.EASE_OUT),
            on_click=lambda e, m=mode: self._set_mode(m),
            content=ft.Row(
                spacing=6,
                alignment=ft.MainAxisAlignment.CENTER,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
                tight=True,
                controls=[
                    ft.Icon(MODE_ICONS[mode], size=15, color=color),
                    ft.Text(
                        MODE_LABELS[mode],
                        size=12,
                        font_family=TITLE_FONT,
                        weight=ft.FontWeight.W_600,
                        color=color,
                        text_align=ft.TextAlign.CENTER,
                    ),
                ],
            ),
        )

    def _refresh_selector(self):
        self._selector.controls = [self._make_mode_chip(mode) for mode in MODE_LABELS]
        if is_mounted(self._selector):
            self._selector.update()

    def _set_mode(self, mode: str):
        if mode == self.mode:
            return
        prev = self.mode
        self.mode = mode
        if prev == MODE_VISUALIZE and mode != MODE_VISUALIZE:
            self._viz_leave()
        if mode == MODE_VISUALIZE:
            self.action_list.stop_playback()
            if self.on_playback_pose is not None:
                self.on_playback_pose(None)
            if self.on_capture_overlay is not None:
                self.on_capture_overlay(None)
            # Put the field in visualize mode immediately so clicks can't select paths
            # even before a capture CSV is loaded.
            if self.on_visualize_frame is not None:
                self.on_visualize_frame(
                    {"path": [], "desired": None, "actual": None}
                )
        self._refresh_selector()
        self._show_mode(mode)

    def _show_mode(self, mode: str, *, flush: bool = True):
        if mode == MODE_ACTIONS:
            self.action_list.set_routine_name(self.selected_routine.name)
            self.action_list.set_dirty(self.selected_routine.dirty)
            self._content_host.content = self.action_list.control
            self.action_list.refresh_capture_overlay()
        elif mode == MODE_ROUTINES:
            self._rebuild_routines_panel()
            self._content_host.content = self._routines_panel()
        elif mode == MODE_SETTINGS:
            self._robot_draft = self.robot_specs.copy()
            self._content_host.content = self._settings_panel()
        else:
            self._content_host.content = self._visualize_panel()
            if self._viz_loaded:
                self._viz_refresh_desired()
                self._viz_sync_chrome(disabled=False)
                self._viz_emit_frame()

        if flush and is_mounted(self._content_host):
            self._content_host.update()

    def _forward_playback_pose(self, pose):
        if self.mode == MODE_VISUALIZE:
            return
        if self.on_playback_pose is not None:
            self.on_playback_pose(pose)

    def _forward_charts(self, action_list: ActionList, timeline, play_time_ms, windows):
        if self.on_charts is not None and action_list is self.action_list:
            self.on_charts(timeline, play_time_ms, windows)

    def ensure_capture_loaded(self) -> str | None:
        """Load the Visualize CSV if needed. Returns an error string, or None."""
        if self._viz_loaded and self._capture_timeline is not None:
            return None
        self._viz_load_capture()
        if self._viz_loaded and self._capture_timeline is not None:
            return None
        return self._viz_status.value or "Failed to load pose capture."

    def _forward_simulate_capture(self, t_ms: float | None):
        if self.mode == MODE_VISUALIZE:
            return
        if self.on_capture_overlay is None:
            return
        if (
            t_ms is None
            or not self.show_actual
            or not self._viz_loaded
            or self._capture_timeline is None
        ):
            self.on_capture_overlay(None)
            return
        self.on_capture_overlay(
            {
                "path": self._capture_path,
                "actual": self._capture_timeline.pose_at(float(t_ms)),
            }
        )

    def _push_pose_visibility(self):
        if self.on_pose_visibility is not None:
            self.on_pose_visibility(self.show_desired, self.show_actual)

    def _sync_action_visibility_switches(self):
        for routine in self.routines:
            if routine.action_list is not None:
                routine.action_list.sync_pose_visibility(
                    self.show_desired, self.show_actual
                )

    def _on_action_pose_visibility(self, *, desired: bool | None = None, actual: bool | None = None):
        if desired is not None:
            self.show_desired = bool(desired)
        if actual is not None:
            self.show_actual = bool(actual)
        self._sync_viz_visibility_switches()
        self._push_pose_visibility()
        # Keep other routines' switches in sync without re-emitting overlay here —
        # the ActionList that fired already handles overlay emit.
        for routine in self.routines:
            if routine.action_list is not None and routine.action_list is not self.action_list:
                routine.action_list.sync_pose_visibility(
                    self.show_desired, self.show_actual
                )

    def _close_modal(self):
        if self._modal is not None and self._modal in self.page.overlay:
            self.page.overlay.remove(self._modal)
            self._modal = None
            self.page.update()

    def _show_modal(self, title: str, body: ft.Control, actions: list[ft.Control]):
        self._close_modal()

        card = ft.Container(
            width=340,
            padding=20,
            bgcolor=ft.Colors.SURFACE,
            border_radius=12,
            border=ft.Border.all(1, ft.Colors.OUTLINE_VARIANT),
            content=ft.Column(
                tight=True,
                spacing=14,
                controls=[
                    title_text(title, size=18),
                    body,
                    ft.Row(alignment=ft.MainAxisAlignment.END, spacing=8, controls=actions),
                ],
            ),
        )

        scrim = ft.Container(expand=True, bgcolor=ft.Colors.with_opacity(0.45, ft.Colors.BLACK))
        self._modal = ft.Stack(
            expand=True,
            controls=[
                scrim,
                ft.Container(
                    expand=True,
                    alignment=ft.Alignment(0, 0),
                    content=card,
                ),
            ],
        )
        self.page.overlay.append(self._modal)
        self.page.update()
