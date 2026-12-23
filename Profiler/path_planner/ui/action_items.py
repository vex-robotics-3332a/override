"""The entries of a routine's action list and their editors."""

import math
from math import cos, degrees, radians, sin

import flet as ft

from hairpin import OptimizedAnchorSpec, solve_optimized
from model.motion import Hairpin, Motion, Segment, clamp_field_coord, clamp_field_point
from model.optimized import Anchor, OptimizedPath, end_anchor, start_anchor
from model.profiling import profile_motion
from model.robot import get_robot_specs
from model.serialize import timeout_from_json
from theme import (
    ACCENT_BORDER,
    ACCENT_CONTAINER,
    ACCENT_LIGHT,
    GREEN_LIGHT,
    MONO_TEXT_STYLE,
    RED,
    RED_LIGHT,
    green_button,
    title_text,
)
from ui.code_editor import CodeEditor
from ui.segment_editors import build_segment_editor
from ui.widgets import (
    EASE_ANIM,
    LEFT_PANEL_WIDTH,
    LIST_CARD_PADDING,
    TITLE_SIZE_LIST,
    TITLE_SIZE_SECTION,
    ListMenu,
    compact_icon_button,
    format_num,
    is_mounted,
    list_row,
    num_field,
    section_title,
    text_field,
    time_label,
)


class ActionGroup:
    """A named, collapsible run of consecutive actions.

    Membership lives on each action (``action.group``); the list stays flat so
    playback, export and parsing ignore groups entirely.
    """

    deletable = True

    def __init__(self, name: str = "Group", collapsed: bool = False):
        self.name = name
        self.collapsed = collapsed
        self.key = f"group-{id(self)}"
        self.on_click = None
        self.on_toggle = None
        self.on_menu = None
        self.on_delete = None
        self.on_hover_change = None
        self.menu: ListMenu | None = None
        self._hovering = False
        self._dragging = False
        self._card: ft.Container | None = None
        self._row: ft.Row | None = None

    def _handle_delete(self, e):
        if self.on_delete is not None:
            self.on_delete(self)

    def _handle_hover(self, e):
        if self.on_hover_change is not None:
            self.on_hover_change(self, str(e.data).lower() == "true")

    def build_header(self, *, selected: bool, count: int, time_ms: float) -> ft.Control:
        if self._card is None:
            self._card = ft.Container(
                expand=True,
                padding=LIST_CARD_PADDING,
                border_radius=8,
                on_click=lambda e: self.on_click and self.on_click(self),
                on_hover=self._handle_hover,
            )
            self.menu = ListMenu(
                self._card,
                expand=True,
                on_choose=lambda data: self.on_menu and self.on_menu(self, data),
            )
            self._row = list_row(self, self.menu.control, reorderable=True, delete_tooltip="Delete group")
        if selected:
            self._card.bgcolor, self._card.border = ACCENT_CONTAINER, ft.Border.all(2, ACCENT_BORDER)
        elif self._hovering:
            self._card.bgcolor, self._card.border = ft.Colors.SURFACE_CONTAINER_HIGH, ft.Border.all(2, ft.Colors.OUTLINE)
        else:
            self._card.bgcolor = ft.Colors.SURFACE_CONTAINER_HIGHEST
            self._card.border = ft.Border.all(1, ft.Colors.OUTLINE_VARIANT)
        # Separate tap target so collapsing doesn't also select the group.
        chevron = ft.Container(
            width=22,
            height=22,
            border_radius=11,
            alignment=ft.Alignment(0, 0),
            tooltip="Expand" if self.collapsed else "Collapse",
            on_click=lambda e: self.on_toggle and self.on_toggle(self),
            content=ft.Icon(
                ft.Icons.CHEVRON_RIGHT if self.collapsed else ft.Icons.EXPAND_MORE,
                size=18,
                color=ft.Colors.ON_SURFACE_VARIANT,
            ),
        )
        self._card.content = ft.Row(
            spacing=8,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            controls=[
                chevron,
                ft.Icon(
                    ft.Icons.FOLDER if self.collapsed else ft.Icons.FOLDER_OPEN,
                    size=18,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                ft.Container(expand=True, content=title_text(self.name, size=TITLE_SIZE_LIST)),
                ft.Text(
                    f"{count} item{'s' if count != 1 else ''}",
                    size=12,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                time_label(time_ms),
            ],
        )
        self._row.opacity = 0.55 if self._dragging else 1.0
        if is_mounted(self._card):
            self._card.update()
        return self._row


def normalize_groups(actions: list) -> None:
    """Keep every group one consecutive run (Start is never grouped).

    A run separated from the rest of its group gets its own copy of the group.
    """
    seen: set[int] = set()
    run_src = run_dst = None
    for action in actions:
        group = None if isinstance(action, StartAction) else getattr(action, "group", None)
        if group is None:
            action.group = None
            run_src = run_dst = None
            continue
        if group is run_src:
            action.group = run_dst
            continue
        run_src = group
        run_dst = group if id(group) not in seen else ActionGroup(group.name, group.collapsed)
        seen.add(id(group))
        seen.add(id(run_dst))
        action.group = run_dst


def default_curve_points(previous_pose: tuple[float, float, float] | None) -> list[tuple[float, float]]:
    """Default cubic bezier with control points every 6\" along the previous heading."""
    step = 6.0

    if previous_pose is None:
        px, py, heading = 22.0, 22.0, 0.0
    else:
        px, py, heading = previous_pose

    h = radians(heading)
    return [
        clamp_field_point(px, py),
        clamp_field_point(px + cos(h) * step, py + sin(h) * step),
        clamp_field_point(px + cos(h) * step * 2, py + sin(h) * step * 2),
        clamp_field_point(px + cos(h) * step * 3, py + sin(h) * step * 3),
    ]


def default_points_after_hairpin(hairpin, previous) -> tuple[list[tuple[float, float]], bool]:
    """Place the exit segment on the line of the segment before the hairpin.

    The hairpin is assumed to turn 180°. The new segment starts ahead of the
    hairpin entry by the hairpin's along reach, on the ray through the previous
    segment's last two control points, and continues along that same line.
    It is reversed when the robot entered the hairpin driving forward.
    """
    hairpin.ensure_plan()
    plan = hairpin.plan
    along = plan.along_extent if plan is not None and plan.samples else 10.0
    if previous is not None and hasattr(previous, "points"):
        p2, p3 = previous.points[2], previous.points[3]
        dx, dy = p3[0] - p2[0], p3[1] - p2[1]
        if dx == 0.0 and dy == 0.0:
            p0 = previous.points[0]
            dx, dy = p3[0] - p0[0], p3[1] - p0[1]
        length = (dx * dx + dy * dy) ** 0.5
        ux, uy = (1.0, 0.0) if length < 1e-9 else (dx / length, dy / length)
        x, y = p3
    else:
        x, y, heading = hairpin.start_pose
        travel = radians(heading + (180.0 if hairpin.entry_reversed else 0.0))
        ux, uy = cos(travel), sin(travel)
    start = clamp_field_point(x + ux * along, y + uy * along)
    reversed_exit = not hairpin.entry_reversed
    step = 6.0
    points = [
        start,
        clamp_field_point(start[0] + ux * step, start[1] + uy * step),
        clamp_field_point(start[0] + ux * step * 2, start[1] + uy * step * 2),
        clamp_field_point(start[0] + ux * step * 3, start[1] + uy * step * 3),
    ]
    return points, reversed_exit


EMPHASIS_SELECTED = "selected"
EMPHASIS_NORMAL = "normal"
EMPHASIS_FADED = "faded"


class CanvasSegment:
    """Canvas/render handle for one curve or hairpin within a motion."""

    def __init__(self, motion_action: "MotionAction", segment_index: int):
        self.motion_action = motion_action
        self.segment_index = segment_index
        self.emphasis = EMPHASIS_NORMAL

    @property
    def segment(self) -> Segment:
        segments = self.motion_action.motion.segments
        if not segments:
            raise IndexError("motion has no segments")
        index = min(max(self.segment_index, 0), len(segments) - 1)
        return segments[index]

    @property
    def is_hairpin(self) -> bool:
        return isinstance(self.segment, Hairpin)



class RobotAction:
    type_name = "Action"
    icon = ft.Icons.CIRCLE
    deletable = True

    def __init__(self, name: str, time: float = 0.0):
        self.name = name
        self.time = time
        self.selected = False
        self.key = str(id(self))
        self.on_select = None
        self.on_delete = None
        self.on_change = None
        self.on_hover_change = None
        self.on_menu = None
        self.menu: ListMenu | None = None
        self.group: ActionGroup | None = None
        self._hovering = False
        self._dragging = False
        self._list_index = 0
        self._item = None
        self._row = None

    def summary_controls(self) -> list:
        return []

    def build_editor(self, previous_action: "RobotAction | None") -> ft.Control | None:
        return None

    def end_pose(self):
        return None

    def canvas_color(self) -> str:
        return ft.Colors.YELLOW

    def _bgcolor(self) -> str:
        if self.selected:
            return ACCENT_CONTAINER
        if self._hovering:
            return ft.Colors.SURFACE_CONTAINER_HIGH
        return ft.Colors.SURFACE_CONTAINER_HIGHEST

    def _border(self):
        if self.selected:
            return ft.Border.all(2, ACCENT_BORDER)
        if self._hovering:
            return ft.Border.all(2, ft.Colors.OUTLINE)
        return ft.Border.all(1, ft.Colors.OUTLINE_VARIANT)

    def _list_trailing(self) -> ft.Control | None:
        """Right-aligned value next to the title in list cards."""
        return None

    def _list_header_row(self, leading: ft.Control | None = None) -> ft.Row:
        trailing = self._list_trailing()
        return ft.Row(
            spacing=8,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            controls=[
                leading or ft.Icon(self.icon, size=18, color=ft.Colors.ON_SURFACE_VARIANT),
                ft.Container(expand=True, content=title_text(self.name, size=TITLE_SIZE_LIST)),
                *([trailing] if trailing is not None else []),
            ],
        )

    def _with_context_menu(self, content: ft.Control, *, expand: bool = True) -> ft.Control:
        """Right-click menu; ActionList fills in the items (see ``_menu_spec``)."""
        self.menu = ListMenu(
            content,
            expand=expand,
            on_choose=lambda data: self.on_menu and self.on_menu(self, data),
        )
        return self.menu.control

    def build_list_item(self, reorderable: bool = False) -> ft.Control:
        # Reuse the same controls across rebuilds: replacing the card while
        # the pointer is over it (hover triggers a rebuild) swallows clicks.
        if self._item is None:
            self._item = ft.Container(
                expand=True,
                padding=LIST_CARD_PADDING,
                border_radius=8,
                on_click=self._handle_click,
                on_hover=self._handle_hover,
            )
            self._row = list_row(
                self,
                self._with_context_menu(self._item),
                reorderable=reorderable,
                delete_tooltip="Delete",
            )
        self._item.bgcolor = self._bgcolor()
        self._item.border = self._border()
        self._item.content = self._list_header_row()
        self._row.opacity = 0.55 if self._dragging else 1.0
        if is_mounted(self._item):
            self._item.update()
        return self._row

    def _notify_change(self, *, commit: bool = False):
        if self.on_change is not None:
            self.on_change(self, commit=commit)

    def _handle_click(self, e):
        if self.on_select is not None:
            self.on_select(self)

    def _handle_hover(self, e):
        hovering = str(e.data).lower() == "true"
        if self.on_hover_change is not None:
            self.on_hover_change(self, hovering)

    def _handle_delete(self, e):
        if self.on_delete is not None:
            self.on_delete(self)


class StartAction(RobotAction):
    type_name = "Start"
    icon = ft.Icons.MY_LOCATION
    deletable = False

    def __init__(self, x: float = 22.0, y: float = 22.0, heading: float = 0.0, name: str = "Start"):
        super().__init__(name)
        self.x = clamp_field_coord(x)
        self.y = clamp_field_coord(y)
        self.heading = heading

    def end_pose(self):
        return (self.x, self.y, self.heading)

    def _list_trailing(self) -> ft.Control:
        return time_label(self.time)

    def build_editor(self, previous_action) -> ft.Control:
        def apply(attr, clamp=False):
            def set_value(v):
                if clamp:
                    v = clamp_field_coord(v)
                setattr(self, attr, v)

            def on_apply(v):
                set_value(v)
                self._notify_change(commit=False)

            def on_commit(v):
                set_value(v)
                self._notify_change(commit=True)

            return on_apply, on_commit

        x_apply, x_commit = apply("x", clamp=True)
        y_apply, y_commit = apply("y", clamp=True)
        heading_apply, heading_commit = apply("heading")
        time_apply, time_commit = apply("time")

        return ft.Column(
            spacing=10,
            controls=[
                section_title("Starting pose", TITLE_SIZE_SECTION),
                ft.Row(
                    spacing=8,
                    controls=[
                        num_field("X (in)", self.x, x_apply, on_commit=x_commit, clamp_field=True),
                        num_field("Y (in)", self.y, y_apply, on_commit=y_commit, clamp_field=True),
                        num_field("θ (deg)", self.heading, heading_apply, on_commit=heading_commit),
                        num_field("Time (ms)", self.time, time_apply, on_commit=time_commit),
                    ],
                ),
            ],
        )


class MotionAction(RobotAction):
    type_name = "Motion"
    icon = ft.Icons.ROUTE

    def __init__(
        self,
        motion: Motion,
        motion_id: int = 1,
        code: str = "",
        timeout: float | None = None,
    ):
        self.motion_id = max(1, int(motion_id))
        super().__init__(f"Motion {self.motion_id}")
        self.motion = motion
        # ms, math.inf, or None to follow the profile time. Export-only: the
        # simulation always runs for the profile time.
        self.timeout = timeout
        self.on_timeout_change = None
        # Runs concurrently with the drive (joined with drive_along on export).
        self.code = code
        self.on_code_change = None
        self.code_editor = CodeEditor(
            lambda: self.code,
            lambda text: setattr(self, "code", text),
            self._code_edited,
            hint="action1();",
            min_lines=5,
            max_lines=12,
        )
        self.expanded = False
        self.on_select_motion = None
        self.on_select_segment = None
        self.on_add_segment = None
        self.on_delete_segment = None
        self.on_reorder_segments = None
        self.on_reorder_segments_start = None
        self.on_reorder_segments_end = None
        # (motion, segment_index) -> menu spec, and (motion, segment_index, data) on choose.
        self.segment_menu_spec = None
        self.on_segment_menu = None
        self._motion_card: ft.Container | None = None
        self._segment_menu: ft.Control | None = None
        self._segments_panel: ft.Container | None = None
        self._segments_reorder_list: ft.ReorderableListView | None = None
        self._list_row: ft.Row | None = None
        self._dragging_segment_index: int | None = None
        self.recompute_profile()

    def set_motion_id(self, motion_id: int):
        self.motion_id = max(1, int(motion_id))
        self.name = f"Motion {self.motion_id}"

    def _code_edited(self, commit: bool):
        if self.on_code_change is not None:
            self.on_code_change(self, commit=commit)

    def _timeout_edited(self, commit: bool):
        if self.on_timeout_change is not None:
            self.on_timeout_change(self, commit=commit)

    def recompute_profile(self) -> None:
        self.time = profile_motion(self.motion, f"motion_{self.motion_id}")

    def _list_trailing(self) -> ft.Control:
        return time_label(self.time)

    @property
    def effective_timeout(self) -> float:
        return self.time if self.timeout is None else self.timeout

    def canvas_color(self) -> str:
        return ACCENT_LIGHT

    def end_pose(self):
        pose = self.motion.end_pose()
        if pose is None:
            return None
        x, y, heading_deg = pose
        return (x, y, heading_deg)

    def previous_pose_for_segment(self, segment_index: int, previous_action: "RobotAction | None"):
        if segment_index > 0:
            return self.motion.segments[segment_index - 1].end_pose()
        if previous_action is not None:
            return previous_action.end_pose()
        return None

    def _segment_bgcolor(self, segment_index: int, selected_segments: set[int]) -> str:
        if segment_index in selected_segments:
            return ACCENT_CONTAINER
        return ft.Colors.SURFACE_CONTAINER_HIGH

    def _segment_border(self, segment_index: int, selected_segments: set[int]):
        if segment_index in selected_segments:
            return ft.Border.all(2, ACCENT_BORDER)
        return ft.Border.all(1, ft.Colors.OUTLINE_VARIANT)

    def _add_segment_menu(self, on_add_segment) -> ft.Control:
        def item(label: str, icon, kind: str) -> ft.PopupMenuItem:
            return ft.PopupMenuItem(
                content=ft.Text(label, size=13),
                icon=ft.Icon(icon, size=16),
                height=36,
                on_click=lambda e: on_add_segment(kind),
            )

        # Fixed-size box so the button doesn't make the row taller.
        return ft.Container(
            width=22,
            height=22,
            content=ft.PopupMenuButton(
                content=ft.Icon(ft.Icons.ADD, size=18, color=GREEN_LIGHT),
                tooltip="Add segment",
                padding=0,
                menu_position=ft.PopupMenuPosition.UNDER,
                items=[
                    item("Curve", ft.Icons.TIMELINE, "curve"),
                    item("Line", ft.Icons.HORIZONTAL_RULE, "line"),
                    item("Hairpin", ft.Icons.U_TURN_LEFT, "hairpin"),
                ],
            ),
        )

    def _segment_summary(self, segment: Segment, segment_index: int, duration_ms: float) -> ft.Control:
        if isinstance(segment, Hairpin):
            icon = ft.Icons.U_TURN_LEFT if segment.direction == "left" else ft.Icons.U_TURN_RIGHT
            detail = f"{abs(degrees(segment.turn_rad)):.0f}°" + (
                " · optimal" if segment.optimal else ""
            )
        else:
            icon = ft.Icons.HORIZONTAL_RULE if type(segment).__name__ == "Line" else ft.Icons.TIMELINE
            detail = f"{segment.max_speed:.0f}%"
        return ft.Row(
            spacing=8,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            controls=[
                ft.Icon(icon, size=14, color=ft.Colors.ON_SURFACE_VARIANT),
                ft.Text(
                    self.motion.segment_label(segment_index),
                    size=13,
                    weight=ft.FontWeight.BOLD,
                    expand=True,
                ),
                ft.Text(detail, size=12, color=ft.Colors.ON_SURFACE_VARIANT),
                time_label(duration_ms),
            ],
        )

    def _make_segment_row(
        self,
        segment: Segment,
        segment_index: int,
        selected_segments: set[int],
        on_segment_click,
        on_delete_segment,
        duration_ms: float,
    ) -> ft.Control:
        def handle_click(e, index=segment_index):
            on_segment_click(index)

        def handle_menu(data, index=segment_index):
            if self.on_segment_menu is not None:
                self.on_segment_menu(self, index, data)

        card = ft.Container(
            expand=True,
            padding=LIST_CARD_PADDING,
            border_radius=8,
            bgcolor=self._segment_bgcolor(segment_index, selected_segments),
            border=self._segment_border(segment_index, selected_segments),
            on_click=handle_click,
            content=self._segment_summary(segment, segment_index, duration_ms),
        )
        menu = ListMenu(card, expand=True, on_choose=handle_menu)
        if self.segment_menu_spec is not None:
            menu.sync(self.segment_menu_spec(self, segment_index))
        delete_btn = compact_icon_button(
            ft.Icons.DELETE_OUTLINE,
            color=RED_LIGHT,
            tooltip="Delete segment",
            disabled=len(self.motion.segments) <= 1,
            on_click=lambda e, index=segment_index: on_delete_segment(index),
        )
        return ft.Row(
            key=segment.key,
            spacing=4,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            opacity=0.55 if self._dragging_segment_index == segment_index else 1.0,
            controls=[
                ft.ReorderableDragHandle(
                    content=ft.Icon(
                        ft.Icons.DRAG_HANDLE,
                        size=18,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                ),
                menu.control,
                delete_btn,
            ],
        )

    def _on_segments_reorder(self, e: ft.OnReorderEvent):
        if self.on_reorder_segments is not None:
            self.on_reorder_segments(self, e)

    def _on_segments_reorder_start(self, e: ft.OnReorderEvent):
        if self.on_reorder_segments_start is not None:
            self.on_reorder_segments_start(self, e)

    def _on_segments_reorder_end(self, e: ft.OnReorderEvent):
        if self.on_reorder_segments_end is not None:
            self.on_reorder_segments_end(self, e)

    def _sync_segments_panel(
        self,
        selected_segments: set[int],
        on_segment_click,
        on_delete_segment,
    ):
        if self._segments_reorder_list is None:
            self._segments_reorder_list = ft.ReorderableListView(
                spacing=6,
                padding=ft.Padding.only(left=8),
                show_default_drag_handles=False,
                on_reorder=self._on_segments_reorder,
                on_reorder_start=self._on_segments_reorder_start,
                on_reorder_end=self._on_segments_reorder_end,
            )

        if self.expanded:
            self._segments_panel.padding = ft.Padding.only(bottom=8)
            durations = [end - start for start, end in self.motion.segment_spans]
            self._segments_reorder_list.controls = [
                self._make_segment_row(
                    segment,
                    i,
                    selected_segments,
                    on_segment_click,
                    on_delete_segment,
                    durations[i] if i < len(durations) else 0.0,
                )
                for i, segment in enumerate(self.motion.segments)
            ]
            self._segments_panel.content = self._segments_reorder_list
            self._segments_panel.opacity = 1.0
        else:
            self._segments_panel.padding = ft.Padding.all(0)
            self._segments_reorder_list.controls = []
            self._segments_panel.content = self._segments_reorder_list
            self._segments_panel.opacity = 0.0

    def _sync_motion_card(
        self,
        selected_segments: set[int],
        on_motion_click,
        on_add_segment,
        on_segment_click,
        on_delete_segment,
    ):
        self._motion_card.bgcolor = self._bgcolor()
        self._motion_card.border = self._border()
        self._motion_card.on_click = on_motion_click
        chevron = ft.Icon(
            ft.Icons.EXPAND_MORE if self.expanded else ft.Icons.CHEVRON_RIGHT,
            size=18,
            color=ft.Colors.ON_SURFACE_VARIANT,
        )
        header = self._list_header_row(leading=chevron)
        if self.expanded:
            if self._segment_menu is None:
                self._segment_menu = self._add_segment_menu(on_add_segment)
            header.controls.append(self._segment_menu)
        self._motion_card.content = header
        self._sync_segments_panel(selected_segments, on_segment_click, on_delete_segment)

    def _ensure_list_row(
        self,
        reorderable: bool,
        selected_segments: set[int],
    ) -> ft.Control:
        def on_motion_click(e):
            if self.on_select_motion is not None:
                self.on_select_motion(self)

        def on_add_segment(kind: str):
            if self.on_add_segment is not None:
                self.on_add_segment(self, kind)

        def on_segment_click(index: int):
            if self.on_select_segment is not None:
                self.on_select_segment(self, index)

        def on_delete_segment(index: int):
            if self.on_delete_segment is not None:
                self.on_delete_segment(self, index)

        if self._segments_panel is None:
            self._segments_panel = ft.Container(
                animate_size=EASE_ANIM,
                animate_opacity=EASE_ANIM,
                clip_behavior=ft.ClipBehavior.HARD_EDGE,
                opacity=0,
                content=ft.Column(spacing=6, tight=True),
            )

        if self._motion_card is None:
            self._motion_card = ft.Container(
                padding=LIST_CARD_PADDING,
                border_radius=8,
                on_hover=self._handle_hover,
            )

        self._sync_motion_card(
            selected_segments, on_motion_click, on_add_segment, on_segment_click, on_delete_segment
        )

        if self._list_row is None:
            card_body = ft.Column(
                spacing=6,
                tight=True,
                horizontal_alignment=ft.CrossAxisAlignment.STRETCH,
                controls=[
                    self._with_context_menu(self._motion_card, expand=False),
                    self._segments_panel,
                ],
            )
            card = ft.Container(expand=True, content=card_body)
            self._item = card
            self._list_row = list_row(
                self, card, reorderable=reorderable, delete_tooltip="Delete motion"
            )
        else:
            self._list_row.opacity = 0.55 if self._dragging else 1.0
        # Keep the handle and delete button beside the header once curves show.
        self._list_row.vertical_alignment = (
            ft.CrossAxisAlignment.START if self.expanded else ft.CrossAxisAlignment.CENTER
        )

        if is_mounted(self._segments_panel):
            self._segments_panel.update()
        if is_mounted(self._segments_reorder_list):
            self._segments_reorder_list.update()
        if is_mounted(self._motion_card):
            self._motion_card.update()

        return self._list_row

    def build_list_item(
        self,
        reorderable: bool = False,
        selected_segments: set[int] | None = None,
    ) -> ft.Control:
        return self._ensure_list_row(reorderable, selected_segments or set())

    def build_motion_editor(self) -> ft.Control:
        def g1_change(e):
            self.motion.g1_continuity = bool(e.control.value)
            self._notify_change(commit=True)

        def snap_change(e):
            self.motion.snap_to_previous = bool(e.control.value)
            self._notify_change(commit=True)

        def start_speed_apply(v):
            self.motion.start_speed = max(0.0, v)
            self._notify_change(commit=False)

        def start_speed_commit(v):
            self.motion.start_speed = max(0.0, v)
            self._notify_change(commit=True)

        def end_speed_apply(v):
            self.motion.end_speed = max(0.0, v)
            self._notify_change(commit=False)

        def end_speed_commit(v):
            self.motion.end_speed = max(0.0, v)
            self._notify_change(commit=True)

        def timeout_text() -> str:
            if self.timeout is None:
                return ""
            if math.isinf(self.timeout):
                return "inf"
            return format_num(self.timeout)

        def parse_timeout(raw: str) -> tuple[bool, float | None]:
            text = raw.strip()
            if not text:
                return True, None
            value = timeout_from_json(text)
            return value is not None, value

        def timeout_change(e):
            ok, value = parse_timeout(e.control.value or "")
            if ok and value != self.timeout:
                self.timeout = value
                self._timeout_edited(commit=False)

        def timeout_blur(e):
            ok, value = parse_timeout(e.control.value or "")
            if ok:
                self.timeout = value
            e.control.value = timeout_text()
            if is_mounted(e.control):
                e.control.update()
            self._timeout_edited(commit=True)

        timeout_field = ft.TextField(
            label="Timeout (ms)",
            value=timeout_text(),
            hint_text=f"{self.time:.0f} (profile time)",
            on_change=timeout_change,
            on_blur=timeout_blur,
            width=LEFT_PANEL_WIDTH,
            text_size=13,
            text_style=MONO_TEXT_STYLE,
            border=ft.InputBorder.OUTLINE,
            border_width=1.5,
            border_color=ft.Colors.OUTLINE,
            focused_border_width=2,
            focused_border_color=ACCENT_BORDER,
        )

        return ft.Column(
            spacing=10,
            controls=[
                ft.Text(
                    f"Motion id: {self.motion_id}",
                    size=13,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                ft.Row(
                    spacing=8,
                    vertical_alignment=ft.CrossAxisAlignment.CENTER,
                    controls=[
                        ft.Text("G1 continuity", size=13),
                        ft.Switch(value=self.motion.g1_continuity, on_change=g1_change),
                    ],
                ),
                ft.Text(
                    "Keeps curve joins tangent-matched within this motion.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                ft.Row(
                    spacing=8,
                    vertical_alignment=ft.CrossAxisAlignment.CENTER,
                    controls=[
                        ft.Text("Snap start to previous", size=13),
                        ft.Switch(value=self.motion.snap_to_previous, on_change=snap_change),
                    ],
                ),
                ft.Text(
                    "Places curve 1 at the previous action's end pose when on.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                num_field(
                    "Start speed %",
                    self.motion.start_speed,
                    start_speed_apply,
                    on_commit=start_speed_commit,
                    width=LEFT_PANEL_WIDTH,
                ),
                num_field(
                    "End speed %",
                    self.motion.end_speed,
                    end_speed_apply,
                    on_commit=end_speed_commit,
                    width=LEFT_PANEL_WIDTH,
                ),
                ft.Text(
                    "Speed at the first / final point. Capped by curvature and the "
                    "first / last curve's max speed; 0 starts from or ends at rest.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                timeout_field,
                ft.Text(
                    "Exported with the profile. Leave blank to use the profile time, "
                    "or enter inf for no timeout. Doesn't change the simulation.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                section_title("Code during motion", TITLE_SIZE_SECTION),
                ft.Text(
                    "Runs at the same time as this drive (joined with drive_along). "
                    "Tab indents, and brackets autocomplete.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                self.code_editor.build(),
            ],
        )

    def build_segment_editor(self, segment_index: int, previous_action: "RobotAction | None") -> ft.Control:
        return build_segment_editor(self, segment_index, previous_action)

    def build_editor(self, previous_action) -> ft.Control | None:
        return self.build_motion_editor()


def is_driven_motion(action) -> bool:
    return isinstance(action, (MotionAction, OptimizedMotionAction))


class CanvasAnchor:
    """Canvas handle for one anchor of an optimized motion."""

    def __init__(self, action: "OptimizedMotionAction", index: int):
        self.action = action
        self.index = index
        self.emphasis = EMPHASIS_NORMAL

    @property
    def anchor(self) -> Anchor:
        anchors = self.action.path.anchors
        index = min(max(self.index, 0), len(anchors) - 1)
        return anchors[index]


class OptimizedMotionAction(RobotAction):
    """SLSQP path through an ordered anchor list, exported like a normal motion."""

    type_name = "Optimized motion"
    icon = ft.Icons.AUTO_GRAPH

    def __init__(
        self,
        path: OptimizedPath | None = None,
        motion_id: int = 1,
        code: str = "",
        timeout: float | None = None,
    ):
        self.motion_id = max(1, int(motion_id))
        super().__init__(f"Motion {self.motion_id}")
        self.path = path if path is not None else OptimizedPath()
        self.timeout = timeout
        self.on_timeout_change = None
        self.code = code
        self.on_code_change = None
        self.code_editor = CodeEditor(
            lambda: self.code,
            lambda text: setattr(self, "code", text),
            self._code_edited,
            hint="action1();",
            min_lines=5,
            max_lines=12,
        )
        self.expanded = False
        self.on_select_motion = None
        self.on_select_anchor = None
        self.on_add_anchor = None
        self.on_delete_anchor = None
        self.on_reorder_anchors = None
        self.on_reorder_anchors_start = None
        self.on_reorder_anchors_end = None
        self.on_update = None
        self._card: ft.Container | None = None
        self._anchors_panel: ft.Container | None = None
        self._anchors_list: ft.ReorderableListView | None = None
        self._list_row: ft.Row | None = None
        self._dragging_anchor_index: int | None = None
        self.recompute_profile()

    def set_motion_id(self, motion_id: int):
        self.motion_id = max(1, int(motion_id))
        self.name = f"Motion {self.motion_id}"

    def _code_edited(self, commit: bool):
        if self.on_code_change is not None:
            self.on_code_change(self, commit=commit)

    def _timeout_edited(self, commit: bool):
        if self.on_timeout_change is not None:
            self.on_timeout_change(self, commit=commit)

    def recompute_profile(self) -> None:
        """Refresh the displayed time. Solving happens only when Update is pressed."""
        self.time = float(self.path.time) if self.path.solved else 0.0

    @property
    def effective_timeout(self) -> float:
        return self.time if self.timeout is None else self.timeout

    @property
    def profile(self) -> list[dict]:
        return list(self.path.profile or [])

    def canvas_color(self) -> str:
        return ACCENT_LIGHT

    def end_pose(self):
        return self.path.end_pose()

    def snap_start(self, pose) -> None:
        self.path.snap_start(pose)
        self.recompute_profile()

    def mark_unsolved(self) -> None:
        self.path.mark_unsolved()
        self.recompute_profile()

    def solve(self) -> bool:
        specs = [
            OptimizedAnchorSpec(
                a.x, a.y, a.heading, a.speed,
                a.constrain_x, a.constrain_y, a.constrain_heading, a.constrain_speed,
            )
            for a in self.path.anchors
        ]
        robot = get_robot_specs().to_profiler_robot()
        solution = solve_optimized(specs, robot)
        if not solution.feasible or not solution.samples:
            self.path.mark_unsolved()
            self.path.solve_message = solution.message or "The solve did not reach every constrained anchor."
            self.recompute_profile()
            return False
        self.path.profile = solution.samples
        self.path.time = 1000.0 * solution.duration_s
        self.path.solved = True
        self.path.solve_message = ""
        self.recompute_profile()
        return True

    def _list_trailing(self) -> ft.Control:
        return time_label(self.time)

    def _anchor_label(self, index: int) -> str:
        if index == 0:
            return "Start"
        if index == len(self.path.anchors) - 1:
            return "End"
        return f"Anchor {index}"

    def _anchor_summary(self, index: int) -> ft.Control:
        anchor = self.path.anchors[index]
        flags = "".join(
            label for label, on in (
                ("x", anchor.constrain_x),
                ("y", anchor.constrain_y),
                ("θ", anchor.constrain_heading),
                ("v", anchor.constrain_speed),
            ) if on
        )
        return ft.Row(
            spacing=8,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            controls=[
                ft.Icon(ft.Icons.PLACE, size=14, color=ft.Colors.ON_SURFACE_VARIANT),
                ft.Text(self._anchor_label(index), size=13, weight=ft.FontWeight.BOLD, expand=True),
                ft.Text(
                    f"{anchor.x:.1f}, {anchor.y:.1f} · {flags}",
                    size=12,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
            ],
        )

    def _make_anchor_row(self, index: int, selected: set[int]) -> ft.Control:
        last = len(self.path.anchors) - 1
        locked = index == 0 or index == last

        def handle_click(e, i=index):
            if self.on_select_anchor is not None:
                self.on_select_anchor(self, i)

        card = ft.Container(
            expand=True,
            padding=LIST_CARD_PADDING,
            border_radius=8,
            bgcolor=ACCENT_CONTAINER if index in selected else ft.Colors.SURFACE_CONTAINER_HIGH,
            border=ft.Border.all(2, ACCENT_BORDER) if index in selected else ft.Border.all(1, ft.Colors.OUTLINE_VARIANT),
            on_click=handle_click,
            content=self._anchor_summary(index),
        )
        delete_btn = compact_icon_button(
            ft.Icons.DELETE_OUTLINE,
            color=RED_LIGHT,
            tooltip="Delete anchor",
            disabled=locked or len(self.path.anchors) <= 2,
            on_click=lambda e, i=index: self.on_delete_anchor and self.on_delete_anchor(self, i),
        )
        handle = (
            ft.Container(width=18)
            if locked
            else ft.ReorderableDragHandle(
                content=ft.Icon(ft.Icons.DRAG_HANDLE, size=18, color=ft.Colors.ON_SURFACE_VARIANT),
            )
        )
        return ft.Row(
            key=f"{self.key}-anchor-{index}",
            spacing=4,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            opacity=0.55 if self._dragging_anchor_index == index else 1.0,
            controls=[handle, card, delete_btn],
        )

    def _sync_anchors_panel(self, selected: set[int]):
        if self._anchors_list is None:
            self._anchors_list = ft.ReorderableListView(
                spacing=6,
                padding=ft.Padding.only(left=8),
                show_default_drag_handles=False,
                on_reorder=lambda e: self.on_reorder_anchors and self.on_reorder_anchors(self, e),
                on_reorder_start=lambda e: self.on_reorder_anchors_start and self.on_reorder_anchors_start(self, e),
                on_reorder_end=lambda e: self.on_reorder_anchors_end and self.on_reorder_anchors_end(self, e),
            )
        if self.expanded:
            self._anchors_panel.padding = ft.Padding.only(bottom=8)
            self._anchors_list.controls = [
                self._make_anchor_row(i, selected) for i in range(len(self.path.anchors))
            ]
            self._anchors_panel.content = self._anchors_list
            self._anchors_panel.opacity = 1.0
        else:
            self._anchors_panel.padding = ft.Padding.all(0)
            self._anchors_list.controls = []
            self._anchors_panel.content = self._anchors_list
            self._anchors_panel.opacity = 0.0

    def build_list_item(self, reorderable: bool = False, selected_anchors: set[int] | None = None) -> ft.Control:
        selected = selected_anchors or set()
        if self._anchors_panel is None:
            self._anchors_panel = ft.Container(
                animate_size=EASE_ANIM,
                animate_opacity=EASE_ANIM,
                clip_behavior=ft.ClipBehavior.HARD_EDGE,
                opacity=0,
                content=ft.Column(spacing=6, tight=True),
            )
        if self._card is None:
            self._card = ft.Container(
                padding=LIST_CARD_PADDING,
                border_radius=8,
                on_hover=self._handle_hover,
            )
        self._card.bgcolor = self._bgcolor()
        self._card.border = self._border()
        self._card.on_click = lambda e: self.on_select_motion and self.on_select_motion(self)
        chevron = ft.Icon(
            ft.Icons.EXPAND_MORE if self.expanded else ft.Icons.CHEVRON_RIGHT,
            size=18,
            color=ft.Colors.ON_SURFACE_VARIANT,
        )
        header = self._list_header_row(leading=chevron)
        if self.expanded:
            header.controls.append(
                compact_icon_button(
                    ft.Icons.ADD,
                    color=GREEN_LIGHT,
                    tooltip="Add anchor",
                    on_click=lambda e: self.on_add_anchor and self.on_add_anchor(self),
                )
            )
        self._card.content = header
        self._sync_anchors_panel(selected)
        if self._list_row is None:
            body = ft.Column(
                spacing=6,
                tight=True,
                horizontal_alignment=ft.CrossAxisAlignment.STRETCH,
                controls=[self._with_context_menu(self._card, expand=False), self._anchors_panel],
            )
            self._item = ft.Container(expand=True, content=body)
            self._list_row = list_row(self, self._item, reorderable=reorderable, delete_tooltip="Delete motion")
        else:
            self._list_row.opacity = 0.55 if self._dragging else 1.0
        self._list_row.vertical_alignment = (
            ft.CrossAxisAlignment.START if self.expanded else ft.CrossAxisAlignment.CENTER
        )
        for control in (self._anchors_panel, self._anchors_list, self._card):
            if control is not None and is_mounted(control):
                control.update()
        return self._list_row

    def _timeout_field(self) -> ft.TextField:
        def timeout_text() -> str:
            if self.timeout is None:
                return ""
            if math.isinf(self.timeout):
                return "inf"
            return format_num(self.timeout)

        def parse_timeout(raw: str) -> tuple[bool, float | None]:
            text = raw.strip()
            if not text:
                return True, None
            value = timeout_from_json(text)
            return value is not None, value

        def timeout_change(e):
            ok, value = parse_timeout(e.control.value or "")
            if ok and value != self.timeout:
                self.timeout = value
                self._timeout_edited(commit=False)

        def timeout_blur(e):
            ok, value = parse_timeout(e.control.value or "")
            if ok:
                self.timeout = value
            e.control.value = timeout_text()
            if is_mounted(e.control):
                e.control.update()
            self._timeout_edited(commit=True)

        return ft.TextField(
            label="Timeout (ms)",
            value=timeout_text(),
            hint_text=f"{self.time:.0f} (profile time)",
            on_change=timeout_change,
            on_blur=timeout_blur,
            width=LEFT_PANEL_WIDTH,
            text_size=13,
            text_style=MONO_TEXT_STYLE,
            border=ft.InputBorder.OUTLINE,
            border_width=1.5,
            border_color=ft.Colors.OUTLINE,
            focused_border_width=2,
            focused_border_color=ACCENT_BORDER,
        )

    def build_anchor_editor(self, index: int) -> ft.Control:
        anchor = self.path.anchors[index]
        locked_start = index == 0
        locked_end_xy = index == len(self.path.anchors) - 1

        def apply_value(attr, clamp=False):
            def set_value(v):
                if clamp:
                    v = clamp_field_coord(v)
                setattr(anchor, attr, v)
                self.mark_unsolved()

            def on_apply(v):
                set_value(v)
                self._notify_change(commit=False)

            def on_commit(v):
                set_value(v)
                self._notify_change(commit=True)

            return on_apply, on_commit

        def toggle(attr):
            def on_change(e):
                if locked_start and attr in ("constrain_x", "constrain_y", "constrain_heading"):
                    return
                if locked_end_xy and attr in ("constrain_x", "constrain_y"):
                    return
                setattr(anchor, attr, bool(e.control.value))
                self.mark_unsolved()
                self._notify_change(commit=True)

            return on_change

        x_apply, x_commit = apply_value("x", clamp=True)
        y_apply, y_commit = apply_value("y", clamp=True)
        h_apply, h_commit = apply_value("heading")
        v_apply, v_commit = apply_value("speed")
        x_field = num_field("X (in)", anchor.x, x_apply, on_commit=x_commit, clamp_field=True)
        y_field = num_field("Y (in)", anchor.y, y_apply, on_commit=y_commit, clamp_field=True)
        if locked_start:
            x_field.disabled = True
            y_field.disabled = True
        heading_field = num_field("θ (deg)", anchor.heading, h_apply, on_commit=h_commit)
        if locked_start:
            heading_field.disabled = True

        def constraint_row(label, attr, locked=False):
            return ft.Row(
                spacing=8,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
                controls=[
                    ft.Text(label, size=13, expand=True),
                    ft.Switch(value=getattr(anchor, attr), on_change=toggle(attr), disabled=locked),
                ],
            )

        return ft.Column(
            spacing=10,
            controls=[
                section_title(self._anchor_label(index), TITLE_SIZE_SECTION),
                ft.Row(spacing=8, controls=[x_field, y_field]),
                ft.Row(
                    spacing=8,
                    controls=[
                        heading_field,
                        num_field("Speed (in/s)", anchor.speed, v_apply, on_commit=v_commit),
                    ],
                ),
                constraint_row("Constrain X", "constrain_x", locked_start or locked_end_xy),
                constraint_row("Constrain Y", "constrain_y", locked_start or locked_end_xy),
                constraint_row("Constrain heading", "constrain_heading", locked_start),
                constraint_row("Constrain speed", "constrain_speed"),
            ],
        )

    def build_editor(self, previous_action) -> ft.Control | None:
        status = "Solved" if self.path.solved else "Unsolved — press Update to solve"
        if self.path.solve_message:
            status = self.path.solve_message
        return ft.Column(
            spacing=10,
            controls=[
                ft.Text(f"Motion id: {self.motion_id}", size=13, color=ft.Colors.ON_SURFACE_VARIANT),
                ft.Text(
                    "Straight red lines stay until Update runs one solve through the anchors.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                green_button("Update", on_click=lambda e: self.on_update and self.on_update(self)),
                ft.Text(status, size=12, color=ft.Colors.ON_SURFACE_VARIANT),
                self._timeout_field(),
                ft.Text(
                    "Exported with the profile. Leave blank to use the profile time, "
                    "or enter inf for no timeout. Doesn't change the simulation.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                section_title("Code during motion", TITLE_SIZE_SECTION),
                ft.Text(
                    "Runs at the same time as this drive (joined with drive_along). "
                    "Tab indents, and brackets autocomplete.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                self.code_editor.build(),
            ],
        )


def default_optimized_path(previous_pose: tuple[float, float, float] | None) -> OptimizedPath:
    start = start_anchor(previous_pose)
    return OptimizedPath(anchors=[start, end_anchor(start)])


class CodeAction(RobotAction):
    """Custom robot code plus a wait, run on its own between motions."""

    type_name = "Action"
    icon = ft.Icons.CODE

    def __init__(self, code: str = "", time: float = 0.0, name: str = "Action"):
        super().__init__(name, time=max(0.0, float(time)))
        self.code = code
        self.action_id = 1
        self.on_code_change = None
        self.code_editor = CodeEditor(
            lambda: self.code,
            lambda text: setattr(self, "code", text),
            self._code_edited,
            hint="action1();",
        )

    def _code_edited(self, commit: bool):
        if self.on_code_change is not None:
            self.on_code_change(self, commit=commit)

    def set_action_id(self, action_id: int):
        self.action_id = max(1, int(action_id))
        self.name = f"Action {self.action_id}"

    def _list_trailing(self) -> ft.Control:
        return time_label(self.time)

    def build_editor(self, previous_action) -> ft.Control:
        def time_apply(v):
            self.time = max(0.0, float(v))
            self._notify_change(commit=False)

        def time_commit(v):
            self.time = max(0.0, float(v))
            self._notify_change(commit=True)

        return ft.Column(
            spacing=10,
            controls=[
                section_title("Robot code", TITLE_SIZE_SECTION),
                ft.Text(
                    "Runs on its own, after the previous motion finishes. "
                    "Tab indents, and brackets autocomplete.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                self.code_editor.build(),
                num_field(
                    "Time (ms)",
                    self.time,
                    time_apply,
                    on_commit=time_commit,
                    width=120,
                ),
            ],
        )


class BreakpointAction(RobotAction):
    """Ends the auto here while on (exported as ``return;``), to test part of a routine."""

    type_name = "Breakpoint"
    icon = ft.Icons.STOP_CIRCLE_OUTLINED

    def __init__(self, enabled: bool = True, name: str = "Breakpoint"):
        super().__init__(name)
        self.enabled = enabled

    def toggle(self):
        self.enabled = not self.enabled
        self._notify_change(commit=True)

    def _fg(self) -> str:
        if self.enabled:
            return RED_LIGHT
        return ft.Colors.with_opacity(0.45, ft.Colors.ON_SURFACE)

    def _bgcolor(self) -> str:
        # Soft fill inside a red outline — not a solid red card.
        if self.enabled:
            return ft.Colors.with_opacity(0.28 if self._hovering else 0.16, RED_LIGHT)
        return ft.Colors.with_opacity(0.14 if self._hovering else 0.07, RED_LIGHT)

    def _border(self):
        if self.selected:
            return ft.Border.all(2, ACCENT_BORDER)
        if self.enabled:
            return ft.Border.all(2, RED)
        return ft.Border.all(1.5, ft.Colors.with_opacity(0.4, RED_LIGHT))

    def _list_header_row(self, leading: ft.Control | None = None) -> ft.Row:
        color = self._fg()
        return ft.Row(
            spacing=8,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            controls=[
                ft.Icon(self.icon, size=18, color=color),
                ft.Container(
                    expand=True,
                    content=title_text(self.name, size=TITLE_SIZE_LIST, color=color),
                ),
                compact_icon_button(
                    ft.Icons.TOGGLE_ON if self.enabled else ft.Icons.TOGGLE_OFF,
                    color=color,
                    tooltip="Turn off" if self.enabled else "Turn on",
                    on_click=lambda e: self.toggle(),
                ),
            ],
        )

    def build_editor(self, previous_action) -> ft.Control:
        def on_name_change(e):
            self.name = (e.control.value or "").strip() or "Breakpoint"
            self._notify_change(commit=False)

        def on_name_commit(e):
            self.name = (e.control.value or "").strip() or "Breakpoint"
            e.control.value = self.name
            if is_mounted(e.control):
                e.control.update()
            self._notify_change(commit=True)

        def on_switch(e):
            self.enabled = bool(e.control.value)
            self._notify_change(commit=True)

        name_field = text_field("Name", self.name, on_name_change, on_blur=on_name_commit)
        name_field.on_submit = on_name_commit

        return ft.Column(
            spacing=10,
            controls=[
                section_title("Breakpoint", TITLE_SIZE_SECTION),
                ft.Text(
                    "While on, the auto ends here (exported as return;) and the simulation "
                    "stops here too. Turn it off to run the whole routine.",
                    size=11,
                    color=ft.Colors.ON_SURFACE_VARIANT,
                ),
                name_field,
                ft.Switch(
                    label="Stop the auto here",
                    value=self.enabled,
                    active_track_color=RED,
                    on_change=on_switch,
                ),
            ],
        )
