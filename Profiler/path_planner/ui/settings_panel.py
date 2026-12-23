"""Settings tab: robot specs, robot picture, paths and field background."""

import flet as ft

from model.robot import set_robot_specs
from settings import save_code_root, save_field_background, save_robot_body_opacity, save_sd_card_path
from theme import BLUE, TITLE_FONT, green_button, title_text
from ui.robot_image import RobotImage, RobotImageEditor, persist_robot_image
from ui.widgets import is_mounted, num_field


class SettingsPanel:
    def _settings_panel(self) -> ft.Control:
        draft = self._robot_draft

        def set_field(attr: str):
            def on_apply(v: float):
                setattr(draft, attr, max(0.0, v))

            return on_apply

        def set_signed_field(attr: str):
            def on_apply(v: float):
                setattr(draft, attr, v)

            return on_apply

        return ft.Container(
            expand=True,
            padding=16,
            border_radius=12,
            bgcolor=ft.Colors.SURFACE_CONTAINER,
            border=ft.Border.all(1, ft.Colors.OUTLINE_VARIANT),
            content=ft.Column(
                spacing=12,
                expand=True,
                scroll=ft.ScrollMode.AUTO,
                controls=[
                    title_text("Settings", size=22),
                    ft.Text(
                        "Project and robot configuration.",
                        size=12,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    ft.Divider(height=1),
                    ft.Text("Paths", size=14, weight=ft.FontWeight.BOLD),
                    self._code_root_field,
                    ft.Text(
                        "Master path to the robot code on this computer. "
                        "Routine relative paths resolve from here (stored in settings.json).",
                        size=11,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    self._sd_card_field,
                    ft.Text(
                        "Root folder for motion profile JSONs. Each routine is written "
                        "as a subdirectory: {sd_card}/{routine}/motionN.json.",
                        size=11,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    ft.Divider(height=1),
                    ft.Text("Field background", size=14, weight=ft.FontWeight.BOLD),
                    ft.Text(
                        "Swap the planner field image between Match and Skills.",
                        size=12,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    self._field_background_selector(),
                    ft.Divider(height=1),
                    ft.Text("Robot profiling", size=14, weight=ft.FontWeight.BOLD),
                    ft.Text(
                        "Changes apply only after confirmation.",
                        size=12,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    ft.Row(
                        spacing=8,
                        controls=[
                            ft.Container(
                                expand=True,
                                content=num_field(
                                    "Linear speed v_max (in/s)", draft.max_speed, set_field("max_speed"), width=None
                                ),
                            ),
                            ft.Container(
                                expand=True,
                                content=num_field(
                                    "Linear accel a₀ (in/s²)", draft.max_accel, set_field("max_accel"), width=None
                                ),
                            ),
                        ],
                    ),
                    ft.Row(
                        spacing=8,
                        controls=[
                            ft.Container(
                                expand=True,
                                content=num_field(
                                    "Angular speed ω_max (rad/s)",
                                    draft.max_angular_speed,
                                    set_field("max_angular_speed"),
                                    width=None,
                                ),
                            ),
                            ft.Container(
                                expand=True,
                                content=num_field(
                                    "Angular accel α₀ (rad/s²)",
                                    draft.max_angular_accel,
                                    set_field("max_angular_accel"),
                                    width=None,
                                ),
                            ),
                        ],
                    ),
                    ft.Text(
                        "First-order model per channel: a(v)=a₀·(1−|v|/v_max) speeding up, "
                        "a=−a₀·(1+|v|/v_max) braking, and the same for turning with α₀ and ω_max. "
                        "Both channels share the wheels: on a curve, v/v_max + ω/ω_max ≤ 1.",
                        size=11,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    num_field("Track width (in)", draft.track_width, set_field("track_width"), width=None),
                    ft.Divider(height=1),
                    ft.Text("Body size", size=14, weight=ft.FontWeight.BOLD),
                    num_field("Length X (in)", draft.length, set_field("length"), width=None),
                    num_field("Width Y (in)", draft.width, set_field("width"), width=None),
                    ft.Divider(height=1),
                    ft.Text("Turning center offset", size=14, weight=ft.FontWeight.BOLD),
                    ft.Text(
                        "Where the robot turns about, relative to the body's center. "
                        "+X is forward along the heading, +Y is to the robot's left. "
                        "Poses and paths track the turning center.",
                        size=11,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    ft.Row(
                        spacing=8,
                        controls=[
                            ft.Container(
                                expand=True,
                                content=num_field(
                                    "Offset X (in)",
                                    draft.turn_offset_x,
                                    set_signed_field("turn_offset_x"),
                                    width=None,
                                ),
                            ),
                            ft.Container(
                                expand=True,
                                content=num_field(
                                    "Offset Y (in)",
                                    draft.turn_offset_y,
                                    set_signed_field("turn_offset_y"),
                                    width=None,
                                ),
                            ),
                        ],
                    ),
                    ft.Container(height=4),
                    green_button("Apply robot changes", on_click=lambda e: self._confirm_apply_robot()),
                    ft.Divider(height=1),
                    ft.Text("Robot image", size=14, weight=ft.FontWeight.BOLD),
                    self._robot_image_section(),
                ],
            ),
        )

    def _robot_image_section(self) -> ft.Control:
        self._robot_image_editor = RobotImageEditor(
            self.robot_image.copy() if self.robot_image is not None else None,
            lambda: self.robot_specs,
            self._on_robot_image_change,
            get_body_opacity=lambda: self.body_opacity,
        )

        def on_body_opacity(e):
            self.body_opacity = float(e.control.value)
            self._robot_image_editor.redraw()
            if self.on_scene_change is not None:
                self.on_scene_change()

        body_slider = ft.Slider(
            min=0.0,
            max=1.0,
            value=self.body_opacity,
            expand=True,
            on_change=on_body_opacity,
            on_change_end=lambda e: save_robot_body_opacity(self.body_opacity),
        )
        return ft.Column(
            spacing=10,
            tight=True,
            controls=[
                ft.Row(
                    spacing=8,
                    vertical_alignment=ft.CrossAxisAlignment.CENTER,
                    controls=[ft.Text("Body box opacity", size=12), body_slider],
                ),
                self._robot_image_editor.control,
            ],
        )

    def _on_robot_image_change(self, image: RobotImage | None, commit: bool):
        self.robot_image = image
        if commit:
            persist_robot_image(image)
        if self.on_scene_change is not None:
            self.on_scene_change()

    def _field_background_selector(self) -> ft.Control:
        self._field_bg_row.controls = [
            self._make_field_bg_chip("match", "Match"),
            self._make_field_bg_chip("skills", "Skills"),
        ]
        return self._field_bg_row

    def _make_field_bg_chip(self, key: str, label: str) -> ft.Container:
        selected = key == self.field_background
        color = ft.Colors.WHITE if selected else ft.Colors.ON_SURFACE_VARIANT
        return ft.Container(
            expand=True,
            padding=ft.Padding.symmetric(horizontal=12, vertical=10),
            border_radius=8,
            bgcolor=BLUE if selected else ft.Colors.SURFACE_CONTAINER_HIGHEST,
            border=ft.Border.all(1, BLUE if selected else ft.Colors.OUTLINE_VARIANT),
            alignment=ft.Alignment(0, 0),
            ink=True,
            on_click=lambda e, k=key: self._set_field_background(k),
            content=ft.Text(
                label,
                size=13,
                font_family=TITLE_FONT,
                weight=ft.FontWeight.W_600,
                color=color,
                text_align=ft.TextAlign.CENTER,
            ),
        )

    def _set_field_background(self, key: str):
        key = save_field_background(key)
        self.field_background = key
        self._field_bg_row.controls = [
            self._make_field_bg_chip("match", "Match"),
            self._make_field_bg_chip("skills", "Skills"),
        ]
        if is_mounted(self._field_bg_row):
            self._field_bg_row.update()
        if self.on_field_background_change is not None:
            self.on_field_background_change(key)

    def _confirm_apply_robot(self):
        draft = self._robot_draft

        def cancel(e):
            self._close_modal()

        def confirm(e):
            self._close_modal()
            self.robot_specs = draft.copy()
            set_robot_specs(self.robot_specs)
            for routine in self.routines:
                if routine.action_list is not None:
                    routine.action_list.reprofile(refresh_ui=False)
            current = self.action_list
            current._rebuild_list()
            current._refresh_timeline(emit_pose=True)
            if current.selected is not None:
                current.refresh_editor()
            if self._robot_image_editor is not None:
                self._robot_image_editor.redraw()
            if self.on_scene_change is not None:
                self.on_scene_change()

        self._show_modal(
            "Apply robot specs?",
            ft.Container(
                width=300,
                content=ft.Text(
                    "Update robot specs and re-profile all routines?\n\n"
                    f"Linear speed v_max: {draft.max_speed:g} in/s\n"
                    f"Linear accel a₀: {draft.max_accel:g} in/s²\n"
                    f"Angular speed ω_max: {draft.max_angular_speed:g} rad/s\n"
                    f"Angular accel α₀: {draft.max_angular_accel:g} rad/s²\n"
                    f"Track width: {draft.track_width:g} in\n"
                    f"Length X: {draft.length:g} in\n"
                    f"Width Y: {draft.width:g} in\n"
                    f"Turn offset: ({draft.turn_offset_x:g}, {draft.turn_offset_y:g}) in"
                ),
            ),
            [
                ft.OutlinedButton("Cancel", on_click=cancel),
                green_button("Apply", on_click=confirm),
            ],
        )

    def _on_code_root_change(self, e):
        self.code_root = e.control.value or ""
        self._refresh_resolved_path_labels()

    def _on_code_root_blur(self, e):
        self.code_root = (e.control.value or "").strip()
        e.control.value = self.code_root
        save_code_root(self.code_root)
        self._refresh_resolved_path_labels()
        if is_mounted(e.control):
            e.control.update()

    def _on_sd_card_change(self, e):
        self.sd_card_path = e.control.value or ""

    def _on_sd_card_blur(self, e):
        self.sd_card_path = (e.control.value or "").strip()
        e.control.value = self.sd_card_path
        save_sd_card_path(self.sd_card_path)
        if is_mounted(e.control):
            e.control.update()
