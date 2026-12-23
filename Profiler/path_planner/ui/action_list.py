"""A routine's editable action list: selection, editing, grouping and reordering."""

import flet as ft

import keys
from model.history import ActionHistory
from model.motion import Curve, Hairpin, Line, Motion
from model.playback import Timeline
from model.serialize import actions_from_json, actions_to_json
from theme import (
    ACCENT,
    BLUE,
    BLUE_LIGHT,
    MUTED,
    blue_button,
    caption,
    green_button,
    panel,
    red_button,
    title_text,
    value_text,
)
from ui.action_items import (
    ActionGroup,
    BreakpointAction,
    EMPHASIS_FADED,
    EMPHASIS_NORMAL,
    EMPHASIS_SELECTED,
    CanvasAnchor,
    CanvasSegment,
    CodeAction,
    MotionAction,
    OptimizedMotionAction,
    RobotAction,
    StartAction,
    default_curve_points,
    default_optimized_path,
    default_points_after_hairpin,
    is_driven_motion,
    normalize_groups,
)
from model.optimized import interior_anchor
from ui.clipboard import ClipboardMixin, shared_clipboard
from ui.code_editor import CodeEditor
from ui.simulate_bar import SimulateMixin
from ui.widgets import (
    EASE_ANIM,
    LEFT_PANEL_WIDTH,
    TITLE_SIZE_EDITOR,
    Submenu,
    TextFocus,
    delete_entry,
    is_mounted,
    tag_line,
    text_field,
    track_text_focus,
)


_GROUP_INDENT = ft.Margin.only(left=20)


# Caret between two characters so both Backspace and forward Delete have
# something to remove (and so count as handled).
EDITOR_FLEX = 4
LIST_FLEX = 5

_KEY_SINK_TEXT = "\u200b\u200b"


_KEY_SINK_SELECTION = ft.TextSelection(base_offset=1, extent_offset=1)


CREATABLE_ACTION_TYPES: dict[str, str] = {
    "Motion": "Cubic bezier path",
    "Optimized motion": "Anchor path solved with SLSQP",
    "Action": "Robot code and a wait",
    "Breakpoint": "Ends the auto here while on",
}


class ActionList(SimulateMixin, ClipboardMixin):
    def __init__(
        self,
        page: ft.Page,
        on_scene_change=None,
        on_playback_pose=None,
        history: ActionHistory | None = None,
        on_dirty=None,
        on_save=None,
        on_export=None,
    ):
        self.page = page
        self.on_scene_change = on_scene_change
        self.on_playback_pose = on_playback_pose
        self.on_dirty = on_dirty
        self.on_save = on_save
        self.on_export = on_export
        # Overlay capture path + actual pose during Simulate (same CSV as Visualize).
        self.on_simulate_capture = None
        self.on_ensure_capture = None
        self.on_pose_visibility = None
        # (timeline, play time ms, selected time windows) for the velocity charts.
        self.on_charts = None
        self.history = history or ActionHistory()
        self._restoring = False
        self._dirty = False
        self.actions: list[RobotAction] = actions_from_json(self.history.current)
        # ``selected`` / ``_selected_segment`` are the primary (editor) selection;
        # ``_multi`` / ``_multi_segments`` hold everything shift-selected with it.
        self.selected: RobotAction | None = None
        self._selected_segment: tuple[MotionAction, int] | None = None
        self._selected_anchor: tuple[OptimizedMotionAction, int] | None = None
        self._multi: list[RobotAction] = []
        self._multi_segments: list[int] = []
        self._selected_group: ActionGroup | None = None
        # Display rows of the list, ("action", action) or ("group", group).
        self._display: list[tuple[str, object]] = []
        self._code_focus: CodeEditor | None = None
        self._modal: ft.Container | None = None
        self._timeline = Timeline()
        self._play_time_ms = 0.0
        self._playing = False
        self._playback_task = None
        self._slider_dragging = False
        self._show_desired = True
        self._show_actual = True

        self._editor_title_text = title_text("", size=TITLE_SIZE_EDITOR)
        self._editor_body = ft.Container(
            opacity=1.0,
            animate_opacity=EASE_ANIM,
            on_animation_end=self._on_editor_fade_end,
        )
        # The editor scrolls on its own, so selecting another entry never moves the list.
        self._editor_shell = panel(
            expand=EDITOR_FLEX,
            padding=ft.Padding.only(left=14, top=12, right=6, bottom=8),
            content=ft.Column(
                spacing=8,
                expand=True,
                controls=[
                    ft.Container(padding=ft.Padding.only(right=8), content=self._editor_title_text),
                    ft.Divider(height=1),
                    ft.Column(
                        expand=True,
                        scroll=ft.ScrollMode.AUTO,
                        controls=[ft.Container(padding=ft.Padding.only(right=10), content=self._editor_body)],
                    ),
                ],
            ),
        )
        self._pending_editor_apply: tuple[str, ft.Control | None] | None = None

        self._reorder_list = ft.ReorderableListView(
            expand=True,
            spacing=8,
            padding=ft.Padding.only(right=8),
            show_default_drag_handles=False,
            on_reorder=self._handle_reorder,
            on_reorder_start=self._handle_reorder_start,
            on_reorder_end=self._handle_reorder_end,
        )

        self._routine_tag = ft.Text("", size=12, color=MUTED)
        self._save_status = ft.Text("All changes saved", size=11, color=MUTED)
        self._undo_button = ft.IconButton(
            icon=ft.Icons.UNDO,
            icon_size=18,
            tooltip="Undo (⌘Z)",
            on_click=lambda e: self.undo(),
            disabled=True,
        )
        self._redo_button = ft.IconButton(
            icon=ft.Icons.REDO,
            icon_size=18,
            tooltip="Redo (⇧⌘Z)",
            on_click=lambda e: self.redo(),
            disabled=True,
        )
        self._save_button = blue_button(
            "Save",
            icon=ft.Icons.SAVE,
            tooltip="Save (⌘S)",
            on_click=lambda e: self.save(),
            disabled=True,
        )
        self._export_button = green_button(
            "Export",
            icon=ft.Icons.UPLOAD_FILE,
            tooltip="Save, export macro, and write motion profiles",
            on_click=lambda e: self.export(),
        )
        self._play_button = ft.IconButton(
            icon=ft.Icons.PLAY_ARROW,
            icon_color=ft.Colors.WHITE,
            bgcolor=BLUE,
            tooltip="Play routine",
            on_click=self._toggle_playback,
        )
        self._play_selection_button = ft.IconButton(
            icon=ft.Icons.PLAY_ARROW,
            icon_color=BLUE_LIGHT,
            tooltip="Play selected motion",
            visible=False,
            on_click=self._toggle_selection_playback,
        )
        # End of the window being played; None plays to the routine's end.
        self._play_end_ms: float | None = None
        self._time_label = value_text("0.00 s", size=12, width=56)
        self._duration_label = value_text("/ 0.00 s", size=12, color=MUTED)
        self._time_slider = ft.Slider(
            min=0,
            max=1,
            value=0,
            divisions=None,
            on_change=self._on_slider_change,
            on_change_start=self._on_slider_drag_start,
            on_change_end=self._on_slider_drag_end,
            expand=True,
        )
        self._desired_switch = ft.Switch(
            label="Desired",
            value=True,
            tooltip="Show the simulated robot pose",
            on_change=self._on_desired_toggle,
        )
        self._actual_switch = ft.Switch(
            label="Actual",
            value=True,
            active_track_color=ft.Colors.ORANGE_400,
            tooltip="Overlay pose_capture path + actual robot (same CSV as Visualize)",
            on_change=self._on_actual_toggle,
        )
        self._simulate_bar = panel(
            padding=ft.Padding.only(left=12, top=8, right=12, bottom=6),
            content=ft.Column(
                spacing=2,
                tight=True,
                controls=[
                    ft.Row(
                        spacing=6,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                        controls=[
                            caption("Simulate"),
                            ft.Container(expand=True),
                            self._time_label,
                            self._duration_label,
                        ],
                    ),
                    ft.Row(
                        spacing=4,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                        controls=[
                            self._play_button,
                            self._play_selection_button,
                            self._time_slider,
                        ],
                    ),
                    ft.Row(
                        spacing=8,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                        controls=[self._desired_switch, self._actual_switch],
                    ),
                ],
            ),
        )
        header = panel(
            padding=ft.Padding.only(left=14, top=10, right=8, bottom=10),
            content=ft.Column(
                spacing=10,
                tight=True,
                controls=[
                    ft.Row(
                        spacing=4,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                        controls=[
                            ft.Column(
                                spacing=0,
                                tight=True,
                                expand=True,
                                controls=[title_text("Actions", size=22), self._routine_tag],
                            ),
                            self._undo_button,
                            self._redo_button,
                        ],
                    ),
                    ft.Row(
                        spacing=8,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                        controls=[
                            green_button(
                                "New action",
                                icon=ft.Icons.ADD,
                                on_click=self._show_new_action_dialog,
                            ),
                            self._save_button,
                            self._export_button,
                            ft.Container(expand=True),
                            self._save_status,
                        ],
                    ),
                ],
            ),
        )
        # Only gets keys while focus is inside the list (sidebar fields don't
        # reach it); entry clicks move focus here.
        # Holds focus for the list. The listener above it still sees every key
        # first, but a text field then claims edit keys (Delete, ⌘V, …) so macOS
        # doesn't play its "unhandled key" beep. Edits to it are undone at once.
        self._key_sink = ft.TextField(
            value=_KEY_SINK_TEXT,
            selection=_KEY_SINK_SELECTION,
            on_change=self._reset_key_sink,
            border=ft.InputBorder.NONE,
            show_cursor=False,
            enable_interactive_selection=False,
            autocorrect=False,
            enable_suggestions=False,
            text_size=1,
        )
        self._keys = ft.KeyboardListener(
            on_key_down=self._on_list_key_down,
            content=ft.Stack(
                expand=True,
                controls=[
                    ft.Container(
                        left=0, top=0, width=1, height=1, opacity=0,
                        clip_behavior=ft.ClipBehavior.HARD_EDGE,
                        content=self._key_sink,
                    ),
                    ft.Container(left=0, top=0, right=0, bottom=0, content=self._reorder_list),
                ],
            ),
        )
        list_pane = panel(
            expand=LIST_FLEX,
            padding=ft.Padding.only(left=10, top=10, right=2, bottom=10),
            # KeyboardListener ignores `expand`.
            content=ft.Container(expand=True, content=self._keys),
        )

        # Outer chrome (padding / page background) is owned by Sidebar.
        self.control = ft.Column(
            spacing=8,
            expand=True,
            controls=[header, self._editor_shell, list_pane, self._simulate_bar],
        )

        # Old files have no end pose; pin each hairpin to the curve that follows, then solve.
        self.pin_hairpin_ends()
        self._profile_all_motions()
        # Align history.current with the live list (profiles recomputed on load).
        self.history.replace_current(self.snapshot())
        self._set_selection_state(self.actions[0], None)
        self._apply_selection(notify=False, animate=False)
        self._refresh_timeline(emit_pose=False)
        self._refresh_history_buttons()
        self.set_dirty(False)

    def set_routine_name(self, name: str):
        self._routine_tag.value = f"Editing {name}" if name else ""
        if is_mounted(self._routine_tag):
            self._routine_tag.update()

    def snapshot(self) -> dict:
        return actions_to_json(self.actions)

    @property
    def actions_doc(self) -> dict:
        return self.history.current

    def _refresh_history_buttons(self):
        self._undo_button.disabled = not self.history.can_undo
        self._redo_button.disabled = not self.history.can_redo
        if is_mounted(self._undo_button):
            self._undo_button.update()
        if is_mounted(self._redo_button):
            self._redo_button.update()

    def set_dirty(self, dirty: bool):
        self._dirty = bool(dirty)
        self._save_button.disabled = not self._dirty
        if self._dirty:
            self._save_status.value = "Unsaved changes"
            self._save_status.color = ACCENT
        else:
            self._save_status.value = "All changes saved"
            self._save_status.color = MUTED
        if is_mounted(self._save_button):
            self._save_button.update()
        if is_mounted(self._save_status):
            self._save_status.update()

    def _mark_dirty(self):
        if self.on_dirty is not None:
            self.on_dirty()

    def save(self):
        if self.on_save is not None:
            self.on_save()

    def export(self):
        if self.on_export is not None:
            self.on_export()

    def commit_history(self) -> bool:
        """Push current action list into history if it changed."""
        if self._restoring:
            return False
        changed = self.history.push(self.snapshot())
        self._refresh_history_buttons()
        if changed:
            self._mark_dirty()
        return changed

    def restore_from_doc(self, doc: dict, *, notify: bool = True):
        """Replace live actions from an actions JSON document."""
        prev_selected_idx = self.actions.index(self.selected) if self.selected in self.actions else 0
        prev_segment_idx = self._selected_segment[1] if self._selected_segment is not None else None

        self._restoring = True
        try:
            if self._playing:
                self.stop_playback()
            self.actions = actions_from_json(doc)
            self.history.replace_current(self.snapshot())

            # Best-effort selection restore.
            idx = min(prev_selected_idx, len(self.actions) - 1)
            action = self.actions[idx]
            if isinstance(action, MotionAction) and action.motion.segments:
                segment_idx = 0 if prev_segment_idx is None else min(prev_segment_idx, len(action.motion.segments) - 1)
                self._set_selection_state(action, (action, segment_idx))
            else:
                self._selected_anchor = None
                self._set_selection_state(action, None)

            self._apply_selection(notify=notify, animate=False)
            self._refresh_history_buttons()
        finally:
            self._restoring = False
        self._mark_dirty()

    def undo(self) -> bool:
        doc = self.history.undo_once()
        if doc is None:
            return False
        self.restore_from_doc(doc)
        return True

    def redo(self) -> bool:
        doc = self.history.redo_once()
        if doc is None:
            return False
        self.restore_from_doc(doc)
        return True

    def start_action(self) -> StartAction:
        return self.actions[0]

    def motion_actions(self) -> list:
        return [a for a in self.actions if is_driven_motion(a)]

    def previous_action(self, action: RobotAction) -> RobotAction | None:
        """Previous action that establishes a pose.

        Code actions do not move the robot, so they are skipped.
        """
        idx = self.actions.index(action)
        for i in range(idx - 1, -1, -1):
            prev = self.actions[i]
            if prev.end_pose() is not None:
                return prev
        return None

    def _motion_index(self, action: RobotAction) -> int:
        motion_idx = 0
        for a in self.actions:
            if is_driven_motion(a):
                motion_idx += 1
                if a is action:
                    return motion_idx
        return 0

    def _set_selection_state(
        self,
        action: RobotAction | None,
        segment: tuple[MotionAction, int] | None,
        *,
        multi: list[RobotAction] | None = None,
        segments: list[int] | None = None,
        group: ActionGroup | None = None,
    ):
        """Set the primary selection plus any extra shift-selected actions or segments."""
        self.selected = action
        self._selected_segment = segment
        if not isinstance(action, OptimizedMotionAction):
            self._selected_anchor = None
        self._selected_group = group
        if segment is not None:
            self._multi = [segment[0]]
            picked = set(segments or ()) | {segment[1]}
            self._multi_segments = sorted(i for i in picked if 0 <= i < len(segment[0].motion.segments))
        else:
            picked = list(multi or ()) + ([action] if action is not None else [])
            self._multi = [a for a in self.actions if any(a is p for p in picked)]
            self._multi_segments = []
            # Shift-selecting whole groups omits ``group=``; recover it when the
            # selection is exactly one full group so the editor stays group-aware.
            if group is None and self._multi:
                covered = [
                    g for g in self._groups()
                    if self._group_members(g)
                    and all(any(m is a for a in self._multi) for m in self._group_members(g))
                ]
                if (
                    len(covered) == 1
                    and len(self._multi) == len(self._group_members(covered[0]))
                ):
                    self._selected_group = covered[0]
        single = len(self._multi) == 1
        for a in self.actions:
            a.selected = any(a is m for m in self._multi)
            if isinstance(a, MotionAction):
                a.expanded = a is action and (segment is not None or single)
            elif isinstance(a, OptimizedMotionAction):
                a.expanded = a is action and single

    def _is_single(self, action: RobotAction) -> bool:
        return (
            self.selected is action
            and self._selected_segment is None
            and self._selected_anchor is None
            and self._selected_group is None
            and len(self._multi) == 1
        )

    def segment_emphasis(self, motion_action: MotionAction, segment_index: int) -> str:
        """How the field draws a segment: ``selected`` (glowing), ``normal`` or ``faded``."""
        if self._selected_segment is not None:
            if self._selected_segment[0] is not motion_action:
                return EMPHASIS_FADED
            return EMPHASIS_SELECTED if segment_index in self._multi_segments else EMPHASIS_NORMAL
        if not any(isinstance(a, MotionAction) for a in self._multi):
            return EMPHASIS_NORMAL
        return EMPHASIS_SELECTED if any(a is motion_action for a in self._multi) else EMPHASIS_FADED

    def segment_selected(self, motion_action: MotionAction, segment_index: int) -> bool:
        return (
            self._selected_segment is not None
            and self._selected_segment[0] is motion_action
            and segment_index in self._multi_segments
        )

    def _editor_content(self) -> ft.Control | None:
        if self.selected is None:
            return None
        if self._selected_group is not None:
            return self._build_group_editor(self._selected_group)
        if self._selected_segment is not None:
            motion_action, segment_index = self._selected_segment
            if len(self._multi_segments) > 1:
                return self._build_multi_editor()
            return motion_action.build_segment_editor(segment_index, self.previous_action(motion_action))
        if self._selected_anchor is not None:
            action, index = self._selected_anchor
            return action.build_anchor_editor(index)
        if len(self._multi) > 1:
            return self._build_multi_editor()
        if isinstance(self.selected, MotionAction):
            return self.selected.build_motion_editor()
        return self.selected.build_editor(self.previous_action(self.selected))

    def _editor_title(self) -> str:
        if self._selected_group is not None:
            return "Group"
        if self._selected_segment is not None:
            if len(self._multi_segments) > 1:
                return f"{len(self._multi_segments)} segments selected"
            motion_action, segment_index = self._selected_segment
            return motion_action.motion.segment_label(segment_index)
        if self._selected_anchor is not None:
            action, index = self._selected_anchor
            return action._anchor_label(index)
        if len(self._multi) > 1:
            return f"{len(self._multi)} actions selected"
        if self.selected is not None:
            return self.selected.type_name
        return ""

    def _build_multi_editor(self) -> ft.Control:
        if self._selected_segment is not None:
            motion = self._selected_segment[0]
            names = ", ".join(motion.motion.segment_label(i) for i in self._multi_segments)
            summary = f"{names} of {motion.name}"
        else:
            summary = ", ".join(a.name for a in self._multi)
        span = self._selection_span()
        lines = [ft.Text(summary, size=13)]
        if span is not None:
            lines.append(tag_line("Simulated", f"{span[1] - span[0]:.0f} ms", muted=True))
        lines.append(
            ft.Text(
                "Shift-click to add or remove items. Right-click for cut, copy, paste"
                + ("" if self._selected_segment is not None else " and grouping")
                + ".",
                size=12,
                color=ft.Colors.ON_SURFACE_VARIANT,
            )
        )
        return ft.Column(spacing=8, tight=True, controls=lines)

    def _build_group_editor(self, group: ActionGroup) -> ft.Control:
        members = self._group_members(group)

        def rename(e):
            group.name = (e.control.value or "").strip() or "Group"
            self._rebuild_list()

        def commit(e):
            rename(e)
            self.commit_history()

        name_field = text_field("Name", group.name, rename, width=LEFT_PANEL_WIDTH, on_blur=commit)
        name_field.on_submit = commit
        return ft.Column(
            spacing=10,
            tight=True,
            controls=[
                name_field,
                ft.Text(", ".join(a.name for a in members), size=13),
                tag_line("Total", f"{sum(a.time for a in members):.0f} ms", muted=True),
            ],
        )

    def select_motion(self, action: MotionAction, notify: bool = True):
        if self._is_single(action):
            return
        self._set_selection_state(action, None)
        self._apply_selection(notify)

    def select_segment(self, motion_action: MotionAction, segment_index: int, notify: bool = True):
        if self._selected_segment == (motion_action, segment_index) and len(self._multi_segments) == 1:
            return
        self._set_selection_state(motion_action, (motion_action, segment_index))
        self._apply_selection(notify)

    def select_anchor(self, action: OptimizedMotionAction, index: int, notify: bool = True):
        index = min(max(index, 0), len(action.path.anchors) - 1)
        self._selected_anchor = (action, index)
        self._set_selection_state(action, None)
        action.expanded = True
        self._apply_selection(notify)

    def _click_anchor(self, action: OptimizedMotionAction, index: int):
        self.focus_keys()
        self.select_anchor(action, index)

    def select(self, action: RobotAction | None, notify: bool = True):
        if action is None:
            self._set_selection_state(None, None)
            self._apply_selection(notify)
            return
        if isinstance(action, MotionAction):
            self.select_motion(action, notify=notify)
            return
        if isinstance(action, OptimizedMotionAction):
            self._selected_anchor = None
        self._set_selection_state(action, None)
        self._apply_selection(notify)

    def select_many(self, actions: list[RobotAction], *, group: ActionGroup | None = None, notify: bool = True):
        actions = [a for a in self.actions if any(a is x for x in actions)]
        if not actions:
            self.select(None, notify=notify)
            return
        self._set_selection_state(actions[-1], None, multi=actions, group=group)
        self._apply_selection(notify)

    def focus_keys(self):
        """Route keys to the list so its shortcuts work after a click."""
        TextFocus.field = None
        # The action list (and key sink) are unmounted in other sidebar tabs;
        # focusing then raises once the session tears down.
        if not is_mounted(self.control) or not is_mounted(self._key_sink):
            return
        if self.page is None:
            return
        self.page.run_task(self._key_sink.focus)

    def _reset_key_sink(self, e=None):
        self._key_sink.value = _KEY_SINK_TEXT
        self._key_sink.selection = _KEY_SINK_SELECTION
        if is_mounted(self._key_sink):
            self._key_sink.update()

    def _click_action(self, action: RobotAction):
        """List click: shift adds / removes it, otherwise select or deselect it."""
        self.focus_keys()
        if keys.shift_held() and self.selected is not None:
            self._extend_selection([action])
        elif self._is_single(action):
            self.select(None)
        else:
            self.select(action)

    def _click_group(self, group: ActionGroup):
        self.focus_keys()
        members = self._group_members(group)
        if keys.shift_held() and self.selected is not None:
            self._extend_selection(members)
        elif self._is_sole_selected_group(group):
            self.select(None)
        else:
            self.select_many(members, group=group)

    def _click_segment(self, motion_action: MotionAction, segment_index: int):
        self.focus_keys()
        same_motion = self._selected_segment is not None and self._selected_segment[0] is motion_action
        if keys.shift_held() and same_motion:
            picked = list(self._multi_segments)
            if segment_index in picked:
                picked.remove(segment_index)
            else:
                picked.append(segment_index)
            if not picked:
                self.select_motion(motion_action)
                return
            primary = segment_index if segment_index in picked else picked[-1]
            self._set_selection_state(motion_action, (motion_action, primary), segments=picked)
            self._apply_selection(True)
        elif self._selected_segment == (motion_action, segment_index) and len(self._multi_segments) == 1:
            self.select_motion(motion_action)
        else:
            self.select_segment(motion_action, segment_index)

    def _extend_selection(self, items: list[RobotAction]):
        """Toggle ``items`` in the action selection (all out if all were in)."""
        base = list(self._multi)
        if all(any(i is b for b in base) for i in items):
            base = [b for b in base if not any(b is i for i in items)]
        else:
            base += [i for i in items if not any(i is b for b in base)]
        if not base:
            self.select(None)
            return
        primary = items[-1] if any(items[-1] is b for b in base) else base[-1]
        self._set_selection_state(primary, None, multi=base)
        self._apply_selection(True)

    def _apply_editor_content(self, title: str, editor: ft.Control | None):
        if editor is not None:
            track_text_focus(editor)
        self._editor_title_text.value = title
        self._editor_body.content = (
            editor if editor is not None else ft.Text("No editor for this action.")
        )

    def _on_editor_fade_end(self, e: ft.ControlEvent):
        if e.data != "opacity" or self._pending_editor_apply is None:
            return
        title, editor = self._pending_editor_apply
        self._pending_editor_apply = None
        self._apply_editor_content(title, editor)
        self._editor_body.opacity = 1.0
        if is_mounted(self.page):
            self.page.update()

    def _update_editor_panel(self, *, flush: bool = True, animate: bool = False):
        if self.selected is None:
            self._pending_editor_apply = None
            self._editor_shell.visible = False
            self._editor_body.content = ft.Container(height=0)
            self._editor_body.opacity = 1.0
        else:
            # A shell that was hidden never fires the fade's animation-end event.
            was_visible = self._editor_shell.visible
            self._editor_shell.visible = True
            title = self._editor_title()
            editor = self._editor_content()
            if animate and was_visible and self._editor_body.opacity == 1.0:
                self._pending_editor_apply = (title, editor)
                self._editor_body.opacity = 0.0
            else:
                self._pending_editor_apply = None
                self._apply_editor_content(title, editor)
                self._editor_body.opacity = 1.0

        if flush and is_mounted(self.page):
            self.page.update()

    def _apply_selection(self, notify: bool, *, animate: bool = True):
        self._update_editor_panel(flush=False, animate=animate)
        self._rebuild_list(flush=False)
        self._sync_play_buttons()
        self.emit_charts()
        if notify:
            self._notify_scene()
        if is_mounted(self.page):
            self.page.update()

    def refresh_editor(self):
        if self.selected is None:
            return
        self._update_editor_panel(animate=False)

    def pin_hairpin_ends(self) -> None:
        """A hairpin that ends a motion finishes on the next motion's first curve."""
        motions = [a for a in self.motion_actions() if isinstance(a, MotionAction)]
        for action, nxt in zip(motions, motions[1:]):
            if not action.motion.segments or not isinstance(action.motion.segments[-1], Hairpin):
                continue
            hairpin = action.motion.segments[-1]
            first = nxt.motion.segments[0] if nxt.motion.segments else None
            if isinstance(first, Curve):
                hairpin.pin_to(first.start_pose())
                hairpin.exit_curvature = first.start_curvature()
            else:
                hairpin.pinned_end = None
                hairpin.exit_curvature = 0.0

    def apply_live_g1(self, target, point_index: int | None = None):
        """Cheap G1 sync during canvas drags (no profiling / list rebuild)."""
        if isinstance(target, CanvasSegment):
            prev = self.previous_action(target.motion_action)
            # Segment 0 uses the prior action's pose; later segments follow the one before.
            if target.segment_index == 0 and not self._starts_after_hairpin(target.motion_action):
                pose = prev.end_pose() if prev is not None else None
            else:
                pose = None
            target.motion_action.motion.enforce_g1_after_edit(
                target.segment_index,
                point_index if point_index is not None else 0,
                previous_pose=pose,
            )
            self.pin_hairpin_ends()
            return
        if isinstance(target, StartAction):
            self._propagate_g1_from_action(target)
            return
        if isinstance(target, CanvasAnchor):
            target.action.path.set_anchor_xy(target.index, target.anchor.x, target.anchor.y)
            target.action.recompute_profile()

    def _propagate_g1_from_action(self, action: RobotAction):
        idx = self.actions.index(action)
        pose = action.end_pose()
        if pose is None:
            return
        for nxt in self.actions[idx + 1 :]:
            if isinstance(nxt, MotionAction):
                if self._starts_after_hairpin(nxt):
                    self.pin_hairpin_ends()
                elif nxt.motion.g1_continuity or nxt.motion.snap_to_previous:
                    nxt.motion.enforce_g1(previous_pose=pose)
                return
            if isinstance(nxt, OptimizedMotionAction):
                nxt.snap_start(pose)
                return
            if nxt.end_pose() is not None:
                return

    def on_canvas_point_drag_end(self, target):
        """Commit a canvas drag: re-profile, refresh timeline/list/editor."""
        if self._playing:
            self.stop_playback()
        if isinstance(target, CanvasSegment):
            prev = self.previous_action(target.motion_action)
            pose = None if self._starts_after_hairpin(target.motion_action) else (
                prev.end_pose() if prev is not None else None
            )
            target.motion_action.motion.enforce_g1(previous_pose=pose)
            self.pin_hairpin_ends()
            # The hairpin sits in the previous motion when this curve is its end.
            if self._starts_after_hairpin(target.motion_action):
                prev = self.previous_action(target.motion_action)
                if isinstance(prev, MotionAction):
                    prev.recompute_profile()
            profile_action = target.motion_action
        elif isinstance(target, CanvasAnchor):
            # Dragging an anchor marks the path unsolved and does not solve.
            target.action.path.set_anchor_xy(target.index, target.anchor.x, target.anchor.y)
            target.action.recompute_profile()
            profile_action = target.action
        else:
            self._propagate_g1_from_action(target)
            profile_action = None
        self._notify_scene(profile_action=profile_action)
        self._rebuild_list()
        if isinstance(target, CanvasSegment):
            if self._selected_segment == (target.motion_action, target.segment_index):
                self.refresh_editor()
        elif isinstance(target, CanvasAnchor):
            if self._selected_anchor == (target.action, target.index) or self.selected is target.action:
                self.refresh_editor()
        elif self.selected is target:
            self.refresh_editor()
        self.commit_history()

    def _wire_action(self, action: RobotAction):
        action.on_select = self._click_action
        action.on_delete = self._confirm_delete
        action.on_change = self._handle_action_change
        action.on_hover_change = self._handle_hover_change
        action.on_menu = self._handle_menu
        if isinstance(action, MotionAction):
            action.on_select_motion = self._click_action
            action.on_select_segment = self._click_segment
            action.on_add_segment = self._add_segment
            action.on_delete_segment = self._delete_segment
            action.on_reorder_segments = self._handle_segment_reorder
            action.on_reorder_segments_start = self._handle_segment_reorder_start
            action.on_reorder_segments_end = self._handle_segment_reorder_end
            action.on_timeout_change = self._handle_code_change
            action.segment_menu_spec = lambda motion, i: self._menu_spec((motion, i))
            action.on_segment_menu = lambda motion, i, data: self._handle_menu((motion, i), data)
        if isinstance(action, OptimizedMotionAction):
            action.on_select_motion = self._click_action
            action.on_select_anchor = self._click_anchor
            action.on_add_anchor = self._add_anchor
            action.on_delete_anchor = self._delete_anchor
            action.on_reorder_anchors = self._handle_anchor_reorder
            action.on_reorder_anchors_start = self._handle_anchor_reorder_start
            action.on_reorder_anchors_end = self._handle_anchor_reorder_end
            action.on_update = self._update_optimized
            action.on_timeout_change = self._handle_code_change
        if isinstance(action, (MotionAction, OptimizedMotionAction, CodeAction)):
            action.on_code_change = self._handle_code_change
            action.code_editor.on_focus = self._on_code_focus

    def _wire_group(self, group: ActionGroup):
        group.on_click = self._click_group
        group.on_toggle = self._toggle_group_collapsed
        group.on_menu = self._handle_menu
        group.on_delete = self._confirm_delete_group
        group.on_hover_change = self._handle_hover_change

    def _handle_hover_change(self, target, hovering: bool):
        changed = False
        for item in [*self.actions, *self._groups()]:
            new_hover = item is target and hovering
            if item._hovering != new_hover:
                changed = True
            item._hovering = new_hover
        if changed:
            self._rebuild_list()

    def _renumber_motions(self):
        """Assign 1-based motion ids from current list order."""
        for i, action in enumerate(self.motion_actions(), start=1):
            action.set_motion_id(i)
            action._list_index = i

    def _renumber_code_actions(self):
        index = 0
        for action in self.actions:
            if isinstance(action, CodeAction):
                index += 1
                action.set_action_id(index)
                action._list_index = index

    def _on_code_focus(self, editor: CodeEditor):
        self._code_focus = editor

    def handle_keyboard(self, e: ft.KeyboardEvent) -> bool:
        """Indent the focused code box when Tab is pressed."""
        key = e.key or ""
        if key != "Tab" or e.ctrl or e.meta or e.alt:
            return False
        editor = self._code_focus
        if editor is None or not editor.is_active():
            return False
        editor.handle_tab(shift=bool(e.shift))
        return True

    def _handle_code_change(self, action: RobotAction, *, commit: bool = False):
        # Code and timeouts never change paths or sim timing, so skip
        # re-profiling, and keep the editor mounted so the field keeps focus.
        if commit:
            self.commit_history()
            self._rebuild_list()

    def _groups(self) -> list[ActionGroup]:
        groups: list[ActionGroup] = []
        for action in self.actions:
            if action.group is not None and not any(action.group is g for g in groups):
                groups.append(action.group)
        return groups

    def _group_members(self, group: ActionGroup) -> list[RobotAction]:
        return [a for a in self.actions if a.group is group]

    def _group_fully_in_selection(self, group: ActionGroup) -> bool:
        members = self._group_members(group)
        return bool(members) and all(any(m is a for a in self._multi) for m in members)

    def _groups_in_selection(self) -> list[ActionGroup]:
        return [g for g in self._groups() if self._group_fully_in_selection(g)]

    def _is_sole_selected_group(self, group: ActionGroup) -> bool:
        """True when ``group`` alone makes up the current selection."""
        members = self._group_members(group)
        if not members:
            return False
        if self._selected_group is group and len(self._multi) == len(members):
            return True
        return self._group_fully_in_selection(group) and len(self._multi) == len(members)

    def _rebuild_list(self, *, flush: bool = True):
        normalize_groups(self.actions)
        self._renumber_motions()
        self._renumber_code_actions()
        items = []
        display: list[tuple[str, object]] = []
        current_group = None
        for action in self.actions:
            if not isinstance(action, (MotionAction, OptimizedMotionAction, CodeAction)):
                action._list_index = 0
            self._wire_action(action)
            group = action.group
            if group is not None and group is not current_group:
                self._wire_group(group)
                members = self._group_members(group)
                header = group.build_header(
                    selected=self._selected_group is group or self._group_fully_in_selection(group),
                    count=len(members),
                    time_ms=sum(m.time for m in members),
                )
                group.menu.sync(self._menu_spec(group))
                header.margin = None
                items.append(header)
                display.append(("group", group))
            current_group = group
            if group is not None and group.collapsed:
                continue
            if isinstance(action, MotionAction):
                row = action._ensure_list_row(
                    reorderable=True,
                    selected_segments=set(self._multi_segments) if self._selected_segment is not None
                    and self._selected_segment[0] is action else set(),
                )
            elif isinstance(action, OptimizedMotionAction):
                selected_anchors = set()
                if self._selected_anchor is not None and self._selected_anchor[0] is action:
                    selected_anchors.add(self._selected_anchor[1])
                row = action.build_list_item(reorderable=True, selected_anchors=selected_anchors)
            else:
                row = action.build_list_item(reorderable=not isinstance(action, StartAction))
            if action.menu is not None:
                action.menu.sync(self._menu_spec(action))
            if isinstance(action, StartAction):
                row.margin = ft.Margin.only(bottom=6)
            else:
                row.margin = _GROUP_INDENT if group is not None else None
            items.append(row)
            display.append(("action", action))
        self._display = display
        self._reorder_list.controls = items
        if flush and is_mounted(self._reorder_list):
            self._reorder_list.update()

    def _handle_action_change(self, action: RobotAction, *, commit: bool = False):
        if isinstance(action, CodeAction):
            # Wait time changes the simulate clock. Skip re-profiling motions,
            # and leave the code field mounted (a rebuild would drop focus).
            self._refresh_timeline(emit_pose=True)
            if commit:
                self.commit_history()
                self._rebuild_list()
            return
        if isinstance(action, BreakpointAction):
            # Name edits use commit=False so the editor field keeps focus.
            self._rebuild_list()
            if commit:
                self._refresh_timeline(emit_pose=True)
                self.commit_history()
                if self.selected is action:
                    self.refresh_editor()
            return
        if isinstance(action, MotionAction) and (
            action.motion.g1_continuity or action.motion.snap_to_previous
        ):
            prev = self.previous_action(action)
            pose = None if self._starts_after_hairpin(action) else (
                prev.end_pose() if prev is not None else None
            )
            action.motion.enforce_g1(previous_pose=pose)
            self.pin_hairpin_ends()
        elif isinstance(action, StartAction):
            self._propagate_g1_from_action(action)
        elif isinstance(action, OptimizedMotionAction):
            prev = self.previous_action(action)
            action.snap_start(prev.end_pose() if prev is not None else None)
            self._propagate_g1_from_action(action)
        profile_action = action if is_driven_motion(action) else None
        self._notify_scene(profile_action=profile_action)
        if commit:
            self.commit_history()
            self._rebuild_list()
            if self.selected is action:
                self.refresh_editor()

    def _profile_all_motions(self):
        self.pin_hairpin_ends()
        for action in self.motion_actions():
            if isinstance(action, OptimizedMotionAction):
                prev = self.previous_action(action)
                action.snap_start(prev.end_pose() if prev is not None else None)
            action.recompute_profile()

    def reprofile(self, *, refresh_ui: bool = True):
        """Recompute all motion profiles (e.g. after robot specs change)."""
        for action in self.motion_actions():
            if isinstance(action, OptimizedMotionAction):
                action.mark_unsolved()
        self._profile_all_motions()
        # Always rebuild the simulate timeline so duration reflects new profiles.
        self._refresh_timeline(emit_pose=refresh_ui)
        if refresh_ui:
            self._rebuild_list()
            if self.selected is not None:
                self.refresh_editor()
            if self.on_scene_change is not None:
                self.on_scene_change()

    def _starts_after_hairpin(self, motion_action: MotionAction) -> bool:
        prev = self.previous_action(motion_action)
        return (
            isinstance(prev, MotionAction)
            and bool(prev.motion.segments)
            and isinstance(prev.motion.segments[-1], Hairpin)
            and bool(motion_action.motion.segments)
            and isinstance(motion_action.motion.segments[0], Curve)
        )

    def _notify_scene(self, profile_action: RobotAction | None = None):
        self.pin_hairpin_ends()
        if isinstance(profile_action, MotionAction):
            profile_action.recompute_profile()
            self._propagate_g1_from_action(profile_action)
        elif isinstance(profile_action, OptimizedMotionAction):
            profile_action.recompute_profile()
            self._propagate_g1_from_action(profile_action)
        else:
            self._profile_all_motions()
        # Update canvas curve handles before emitting a playback pose — otherwise
        # set_playback_pose → _render can touch stale CanvasSegment indices (e.g. after delete).
        if self.on_scene_change is not None:
            self.on_scene_change()
        self._refresh_timeline(emit_pose=True)

    def _next_motion_id(self) -> int:
        return len(self.motion_actions()) + 1

    def _latest_pose(self, before: int | None = None):
        for action in reversed(self.actions[:before]):
            pose = action.end_pose()
            if pose is not None:
                return pose
        return None

    def _add_motion(self):
        self._insert_motion(len(self.actions))

    def _add_code_action(self):
        self._insert_code_action(len(self.actions))

    def _insert_motion(self, index: int, group: ActionGroup | None = None):
        prev_pose = self._latest_pose(before=index)
        motion = Motion()
        seed_pose = prev_pose if motion.snap_to_previous else None
        motion.segments = [Curve(points=default_curve_points(seed_pose))]
        motion.enforce_g1(previous_pose=prev_pose)
        action = MotionAction(motion, self._next_motion_id())
        action.group = group
        self.actions.insert(index, action)
        # The next motion now starts from this one's end.
        self._propagate_g1_from_action(action)
        self.select_segment(action, 0)
        self.commit_history()

    def _insert_optimized_motion(self, index: int, group: ActionGroup | None = None):
        prev_pose = self._latest_pose(before=index)
        action = OptimizedMotionAction(default_optimized_path(prev_pose), self._next_motion_id())
        action.group = group
        self.actions.insert(index, action)
        self._propagate_g1_from_action(action)
        self.select(action)
        self.commit_history()

    def _insert_code_action(self, index: int, group: ActionGroup | None = None):
        action = CodeAction()
        action.group = group
        self.actions.insert(index, action)
        self.select(action)
        self.commit_history()

    def _insert_breakpoint(self, index: int, group: ActionGroup | None = None):
        action = BreakpointAction()
        action.group = group
        self.actions.insert(index, action)
        self.select(action)
        self.commit_history()

    def _insert_kind(self, kind: str, index: int, group: ActionGroup | None = None):
        if kind == "Motion":
            self._insert_motion(index, group)
        elif kind == "Optimized motion":
            self._insert_optimized_motion(index, group)
        elif kind == "Breakpoint":
            self._insert_breakpoint(index, group)
        else:
            self._insert_code_action(index, group)

    def _insert_relative(self, anchor: RobotAction, where: str, kind: str):
        if anchor not in self.actions:
            return
        index = self.actions.index(anchor) + (1 if where == "after" else 0)
        # Start stays first.
        index = max(1, index)
        # Inserting beside a group member puts the new item in that group.
        self._insert_kind(kind, index, anchor.group)

    def _add_segment(self, motion_action: MotionAction, kind: str = "curve"):
        motion = motion_action.motion
        previous = self.previous_action(motion_action)
        prior_pose = previous.end_pose() if previous is not None else None
        prev_pose = motion.segments[-1].end_pose() if motion.segments else prior_pose
        if kind == "hairpin":
            segment = Hairpin()
            if prev_pose is not None:
                segment.start_pose = prev_pose
        elif motion.segments and isinstance(motion.segments[-1], Hairpin):
            # Assume a 180° hairpin and put the new segment on its far side.
            previous_segment = motion.segments[-2] if len(motion.segments) >= 2 else None
            points, reversed_exit = default_points_after_hairpin(motion.segments[-1], previous_segment)
            if kind == "line":
                segment = Line(points=[points[0], points[3]], reversed=reversed_exit)
            else:
                segment = Curve(points=points, reversed=reversed_exit)
        elif kind == "line":
            points = default_curve_points(prev_pose)
            segment = Line(points=[points[0], points[3]])
        else:
            segment = Curve(points=default_curve_points(prev_pose))
        motion.segments.append(segment)
        if len(motion.segments) > 1:
            motion.join_to_previous(len(motion.segments) - 1)
        elif motion.g1_continuity or motion.snap_to_previous:
            motion.enforce_g1(previous_pose=prior_pose)
        self.pin_hairpin_ends()
        motion_action.recompute_profile()
        self.select_segment(motion_action, len(motion.segments) - 1)
        self.commit_history()

    def _delete_segment(self, motion_action: MotionAction, segment_index: int):
        if len(motion_action.motion.segments) <= 1:
            return
        motion_action.motion.segments.pop(segment_index)
        prev = self.previous_action(motion_action)
        pose = prev.end_pose() if prev is not None else None
        motion_action.motion.enforce_g1(previous_pose=pose)
        if self._selected_segment == (motion_action, segment_index):
            new_index = min(segment_index, len(motion_action.motion.segments) - 1)
            self._selected_segment = (motion_action, new_index)
            self.selected = motion_action
            self._update_editor_panel(flush=False, animate=False)
            self._rebuild_list(flush=False)
            self._notify_scene(motion_action)
            if is_mounted(self.page):
                self.page.update()
        elif (
            self._selected_segment is not None
            and self._selected_segment[0] is motion_action
            and self._selected_segment[1] > segment_index
        ):
            self._selected_segment = (motion_action, self._selected_segment[1] - 1)
            self._rebuild_list()
            self._notify_scene(motion_action)
            if is_mounted(self.page):
                self.page.update()
        else:
            self._rebuild_list()
            self._notify_scene(motion_action)
        self.commit_history()

    def _adjust_selected_segment_after_reorder(
        self, motion_action: MotionAction, old_index: int, new_index: int
    ):
        if self._selected_segment is None or self._selected_segment[0] is not motion_action:
            return
        selected_index = self._selected_segment[1]
        if selected_index == old_index:
            self._selected_segment = (motion_action, new_index)
        elif old_index < selected_index <= new_index:
            self._selected_segment = (motion_action, selected_index - 1)
        elif new_index <= selected_index < old_index:
            self._selected_segment = (motion_action, selected_index + 1)

    def _handle_segment_reorder_start(self, motion_action: MotionAction, e: ft.OnReorderEvent):
        motion_action._dragging_segment_index = e.old_index
        self._rebuild_list()

    def _handle_segment_reorder_end(self, motion_action: MotionAction, e: ft.OnReorderEvent):
        motion_action._dragging_segment_index = None
        self._rebuild_list()

    def _handle_segment_reorder(self, motion_action: MotionAction, e: ft.OnReorderEvent):
        segments = motion_action.motion.segments
        segments.insert(e.new_index, segments.pop(e.old_index))
        self._adjust_selected_segment_after_reorder(motion_action, e.old_index, e.new_index)
        prev = self.previous_action(motion_action)
        pose = prev.end_pose() if prev is not None else None
        motion_action.motion.enforce_g1(previous_pose=pose)
        motion_action._dragging_segment_index = None
        self._rebuild_list()
        self._notify_scene(motion_action)
        self.commit_history()

    def _add_anchor(self, action: OptimizedMotionAction):
        action.path.add_anchor_before_end()
        action.recompute_profile()
        self.select_anchor(action, len(action.path.anchors) - 2)
        self.commit_history()

    def _delete_anchor(self, action: OptimizedMotionAction, index: int):
        if not action.path.delete_anchor(index):
            return
        action.recompute_profile()
        if self._selected_anchor is not None and self._selected_anchor[0] is action:
            new_index = min(index, len(action.path.anchors) - 1)
            self.select_anchor(action, new_index)
        else:
            self._rebuild_list()
            self._notify_scene(action)
        self.commit_history()

    def _handle_anchor_reorder_start(self, action: OptimizedMotionAction, e: ft.OnReorderEvent):
        action._dragging_anchor_index = e.old_index
        self._rebuild_list()

    def _handle_anchor_reorder_end(self, action: OptimizedMotionAction, e: ft.OnReorderEvent):
        action._dragging_anchor_index = None
        self._rebuild_list()

    def _handle_anchor_reorder(self, action: OptimizedMotionAction, e: ft.OnReorderEvent):
        action.path.move_anchor(e.old_index, e.new_index)
        action._dragging_anchor_index = None
        action.recompute_profile()
        self._rebuild_list()
        self._notify_scene(action)
        self.commit_history()

    def _update_optimized(self, action: OptimizedMotionAction):
        prev = self.previous_action(action)
        action.snap_start(prev.end_pose() if prev is not None else None)
        action.solve()
        self._propagate_g1_from_action(action)
        self._notify_scene(action)
        self._rebuild_list()
        if self.selected is action:
            self.refresh_editor()
        self.commit_history()
        if is_mounted(self.page):
            self.page.update()

    def on_field_click(self, field_x: float, field_y: float) -> bool:
        """Insert an anchor when the selected optimized motion's red line is clicked."""
        action = self.selected if isinstance(self.selected, OptimizedMotionAction) else None
        if action is None and self._selected_anchor is not None:
            action = self._selected_anchor[0]
        if action is None or action.path.solved:
            return False
        index, x, y = action.path.nearest_insert(field_x, field_y)
        # Same reach as a path hit, in field inches.
        if (x - field_x) ** 2 + (y - field_y) ** 2 > 4.0 ** 2:
            return False
        before = action.path.anchors[index - 1]
        after = action.path.anchors[index]
        action.path.insert_anchor(index, interior_anchor(x, y, before, after))
        action.recompute_profile()
        self.select_anchor(action, index)
        self.commit_history()
        return True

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

    def _confirm_delete(self, action: RobotAction):
        if not action.deletable:
            return

        def cancel(e):
            self._close_modal()

        def confirm(e):
            self._close_modal()
            idx = self.actions.index(action)
            self.actions.remove(action)
            if any(action is a for a in self._multi):
                self.select(self.actions[min(idx, len(self.actions) - 1)])
            else:
                self._rebuild_list()
                self._notify_scene()
            self.commit_history()

        self._show_modal(
            "Delete action?",
            ft.Container(width=300, content=ft.Text(f'Remove "{action.name}" from the routine?')),
            [
                ft.OutlinedButton("Cancel", on_click=cancel),
                red_button("Delete", on_click=confirm),
            ],
        )

    def _show_new_action_dialog(self, e):
        def close(ev):
            self._close_modal()

        def add_kind(kind: str):
            def handler(ev):
                self._close_modal()
                self._insert_kind(kind, len(self.actions))

            return handler

        icons = {
            "Motion": ft.Icons.ROUTE,
            "Optimized motion": OptimizedMotionAction.icon,
            "Action": ft.Icons.CODE,
            "Breakpoint": BreakpointAction.icon,
        }
        tiles = [
            ft.Container(
                padding=ft.Padding.symmetric(vertical=8),
                ink=True,
                on_click=add_kind(kind),
                content=ft.Row(
                    spacing=12,
                    controls=[
                        ft.Icon(icons.get(kind, ft.Icons.CIRCLE)),
                        ft.Column(
                            spacing=2,
                            tight=True,
                            controls=[
                                ft.Text(kind, weight=ft.FontWeight.BOLD),
                                ft.Text(
                                    description,
                                    size=12,
                                    color=ft.Colors.ON_SURFACE_VARIANT,
                                ),
                            ],
                        ),
                    ],
                ),
            )
            for kind, description in CREATABLE_ACTION_TYPES.items()
        ]

        self._show_modal(
            "New action",
            ft.Container(width=300, content=ft.Column(spacing=4, tight=True, controls=tiles)),
            [ft.OutlinedButton("Cancel", on_click=close)],
        )

    def _handle_reorder_start(self, e: ft.OnReorderEvent):
        idx = e.old_index
        if idx is None or not 0 < idx < len(self._display):
            return
        self._display[idx][1]._dragging = True
        self._rebuild_list()

    def _clear_dragging(self):
        for item in [*self.actions, *self._groups()]:
            item._dragging = False

    def _handle_reorder_end(self, e: ft.OnReorderEvent):
        self._clear_dragging()
        self._rebuild_list()

    def _handle_reorder(self, e: ft.OnReorderEvent):
        """Move a row; a group header moves its whole group.

        A dropped action joins the group of the row it lands in front of.
        Groups don't nest, so a group dropped inside another lands before it.
        """
        self._clear_dragging()
        rows = self._display
        old, new = e.old_index, e.new_index
        if old is None or new is None or old == 0 or new == 0 or old >= len(rows):
            self._rebuild_list()
            return
        kind, obj = rows[old]
        moving = self._group_members(obj) if kind == "group" else [obj]
        rest = rows[:old] + rows[old + 1 :]
        target = rest[new] if new < len(rest) else None
        join = None
        if target is None:
            before = None
        elif target[0] == "group":
            before = self._group_members(target[1])[0]
        else:
            before = target[1]
            if kind == "action":
                join = before.group
            elif before.group is not None:
                before = self._group_members(before.group)[0]
        if before is not None and any(before is m for m in moving):
            self._rebuild_list()
            return
        remaining = [a for a in self.actions if not any(a is m for m in moving)]
        index = len(remaining) if before is None else next(
            i for i, a in enumerate(remaining) if a is before
        )
        if kind == "action":
            obj.group = join
        self.actions = remaining[:index] + moving + remaining[index:]
        self._rebuild_list()
        self._notify_scene()
        self.commit_history()

    # --- Groups -------------------------------------------------------------

    def _toggle_group_collapsed(self, group: ActionGroup):
        group.collapsed = not group.collapsed
        # View state: saved with the routine, but not its own undo step.
        self.history.replace_current(self.snapshot())
        self._mark_dirty()
        self._rebuild_list()

    def _groupable(self, items: list[RobotAction]) -> list[RobotAction] | None:
        """Actions a new group over ``items`` would hold, or None if not allowed.

        Groups the selection touches are absorbed whole, and the result must be
        consecutive and exclude Start.
        """
        if not items or any(isinstance(a, StartAction) for a in items):
            return None
        members = list(items)
        for action in items:
            if action.group is not None:
                members += [
                    m for m in self._group_members(action.group) if not any(m is x for x in members)
                ]
        indices = sorted(self.actions.index(a) for a in members)
        if indices[-1] - indices[0] + 1 != len(indices):
            return None
        result = [self.actions[i] for i in indices]
        first = result[0].group
        if first is not None and all(a.group is first for a in result):
            return None
        return result

    def _unused_group_name(self) -> str:
        taken = {g.name for g in self._groups()}
        n = len(taken) + 1
        while f"Group {n}" in taken:
            n += 1
        return f"Group {n}"

    def _show_group_dialog(self, rename: ActionGroup | None = None):
        if rename is None:
            members = self._groupable(self._multi) if self._selected_segment is None else None
            if members is None:
                self._toast("Select consecutive actions (not Start or segments) to group them.")
                return
            touched = []
            for a in members:
                if a.group is not None and not any(a.group is g for g in touched):
                    touched.append(a.group)
            default = touched[0].name if len(touched) == 1 else self._unused_group_name()
        else:
            members = None
            default = rename.name

        field = text_field("Name", default, None, width=300)
        field.autofocus = True

        def submit(e):
            name = (field.value or "").strip() or "Group"
            self._close_modal()
            if rename is not None:
                rename.name = name
                self._rebuild_list()
                if self._selected_group is rename:
                    self.refresh_editor()
            else:
                group = ActionGroup(name)
                for action in members:
                    action.group = group
                self.select_many(members, group=group)
            self.commit_history()

        field.on_submit = submit
        self._show_modal(
            "Rename group" if rename is not None else "New group",
            field,
            [
                ft.OutlinedButton("Cancel", on_click=lambda e: self._close_modal()),
                green_button("Rename" if rename is not None else "Group", on_click=submit),
            ],
        )

    def _ungroup(self, group: ActionGroup | None):
        if group is None:
            return
        self._ungroup_many([group])

    def _ungroup_many(self, groups: list[ActionGroup | None]):
        unique: list[ActionGroup] = []
        for group in groups:
            if group is not None and not any(group is g for g in unique):
                unique.append(group)
        if not unique:
            return
        members: list[RobotAction] = []
        for group in unique:
            members.extend(self._group_members(group))
        for action in members:
            action.group = None
        if members and any(any(m is a for a in self._multi) for m in members):
            self.select_many(members)
        else:
            self._rebuild_list()
        self.commit_history()

    def _confirm_delete_group(self, group: ActionGroup):
        members = self._group_members(group)

        def ungroup(e):
            self._close_modal()
            self._ungroup(group)

        def confirm(e):
            self._close_modal()
            idx = self.actions.index(members[0])
            self.actions = [a for a in self.actions if a.group is not group]
            self.select(self.actions[min(idx, len(self.actions) - 1)])
            self.commit_history()

        count = len(members)
        self._show_modal(
            "Delete group?",
            ft.Container(
                width=300,
                content=ft.Text(
                    f'Remove "{group.name}" and its {count} item{"s" if count != 1 else ""} '
                    "from the routine?"
                ),
            ),
            [
                ft.OutlinedButton("Cancel", on_click=lambda e: self._close_modal()),
                ft.OutlinedButton("Ungroup", on_click=ungroup),
                red_button("Delete", on_click=confirm),
            ],
        )

    # --- Context menu -------------------------------------------------------

    def _target_selected(self, target) -> bool:
        """Whether a right-clicked row is part of the current selection."""
        if isinstance(target, tuple):
            return self.segment_selected(*target)
        if isinstance(target, ActionGroup):
            return self._selected_group is target or self._group_fully_in_selection(target)
        return self._selected_segment is None and any(target is a for a in self._multi)

    def _menu_spec(self, target) -> list:
        """Items for a row's right-click menu (see ``ListMenu.sync``)."""
        clip = shared_clipboard["data"]
        selected = self._target_selected(target)
        if isinstance(target, tuple):
            motion, _ = target
            count = len(self._multi_segments) if selected else 1
            keeps_none = count >= len(motion.motion.segments)
            return [
                ("Cut", ft.Icons.CONTENT_CUT, ("cut",), "⌘X", keeps_none),
                ("Copy", ft.Icons.CONTENT_COPY, ("copy",), "⌘C", False),
                ("Paste after", ft.Icons.CONTENT_PASTE, ("paste",), "⌘V", clip is None),
                None,
                delete_entry(count, keeps_none),
            ]
        if isinstance(target, ActionGroup):
            items = self._multi if selected else self._group_members(target)
        else:
            items = self._multi if selected else [target]
        copyable = any(not isinstance(a, StartAction) for a in items)
        spec = [
            ("Cut", ft.Icons.CONTENT_CUT, ("cut",), "⌘X", not copyable),
            ("Copy", ft.Icons.CONTENT_COPY, ("copy",), "⌘C", not copyable),
            ("Paste after", ft.Icons.CONTENT_PASTE, ("paste",), "⌘V", clip is None),
            None,
        ]
        if isinstance(target, ActionGroup):
            groups = self._groups_in_selection() if selected else [target]
            multi_groups = len(groups) > 1
            delete_label = (
                f"Delete {len(groups)} groups" if multi_groups else "Delete group"
            )
            return spec + [
                ("Rename group…", ft.Icons.EDIT, ("rename",), None, multi_groups),
                (
                    "Ungroup" if not multi_groups else f"Ungroup {len(groups)} groups",
                    ft.Icons.FOLDER_OFF,
                    ("ungroup",),
                    None,
                    False,
                ),
                None,
                (delete_label, ft.Icons.DELETE_OUTLINE, ("delete",), None, False, True),
            ]
        spec.append(
            (
                "Group selection…" if len(items) > 1 else "Group…",
                ft.Icons.CREATE_NEW_FOLDER,
                ("group",),
                "⌘G",
                self._groupable(items) is None,
            )
        )
        if target.group is not None:
            spec.append(("Ungroup", ft.Icons.FOLDER_OFF, ("ungroup",), None, False))
        spec.append(None)
        if isinstance(target, BreakpointAction):
            spec.append(
                (
                    "Turn breakpoint off" if target.enabled else "Turn breakpoint on",
                    ft.Icons.TOGGLE_OFF if target.enabled else ft.Icons.TOGGLE_ON,
                    ("toggle_breakpoint",),
                    None,
                    False,
                )
            )
        # Nothing may precede Start.
        no_before = not target.deletable
        icons = {
            "Motion": ft.Icons.ROUTE,
            "Optimized motion": OptimizedMotionAction.icon,
            "Action": ft.Icons.CODE,
            "Breakpoint": BreakpointAction.icon,
        }
        insert = [
            (f"{kind} {where}", icons[kind], ("insert", where, kind), None, where == "before" and no_before)
            for where in ("before", "after")
            for kind in CREATABLE_ACTION_TYPES
        ]
        insert.insert(len(CREATABLE_ACTION_TYPES), None)
        return spec + [
            Submenu("Insert action", ft.Icons.ADD, insert),
            None,
            delete_entry(sum(1 for a in items if a.deletable), not copyable),
        ]

    def _handle_menu(self, target, data: tuple):
        op = data[0]
        if op == "insert":
            self._insert_relative(target, data[1], data[2])
            return
        if op == "toggle_breakpoint":
            target.toggle()
            return
        if not self._target_selected(target):
            if isinstance(target, tuple):
                self.select_segment(*target)
            elif isinstance(target, ActionGroup):
                self.select_many(self._group_members(target), group=target)
            else:
                self.select(target)
        if op == "copy":
            self.copy_selection()
        elif op == "cut":
            self.cut_selection()
        elif op == "paste":
            self.paste()
        elif op == "group":
            self._show_group_dialog()
        elif op == "rename":
            self._show_group_dialog(rename=target)
        elif op == "ungroup":
            if isinstance(target, ActionGroup) and self._target_selected(target):
                groups = self._groups_in_selection() or [target]
            else:
                g = target if isinstance(target, ActionGroup) else getattr(target, "group", None)
                groups = [g] if g is not None else []
            self._ungroup_many(groups)
        elif op == "delete":
            self.delete_selection()

    def delete_selection(self) -> bool:
        """Remove the selected segments, group or actions; a toast offers Undo."""
        if self.selected is None:
            return False
        label = self._selection_label()
        if self._selected_segment is not None:
            motion = self._selected_segment[0]
            picked = sorted(self._multi_segments)
            if len(picked) >= len(motion.motion.segments):
                self._toast("A motion needs at least one segment. Delete the motion instead.")
                return False
            for i in reversed(picked):
                motion.motion.segments.pop(i)
            prev = self.previous_action(motion)
            motion.motion.enforce_g1(previous_pose=prev.end_pose() if prev is not None else None)
            self._set_selection_state(
                motion, (motion, min(picked[0], len(motion.motion.segments) - 1))
            )
            self._apply_selection(True)
        else:
            # ``_multi`` already holds every selected action, including whole groups.
            removed = [a for a in self._multi if a.deletable]
            if not removed:
                return False
            first_index = self.actions.index(removed[0])
            self.actions = [a for a in self.actions if not any(a is r for r in removed)]
            self.select(self.actions[min(first_index, len(self.actions)) - 1])
        self.commit_history()
        self._toast(f"Deleted {label}", undo=True)
        return True

    def _on_list_key_down(self, e: ft.KeyDownEvent):
        if TextFocus.field is not None or self._modal is not None:
            return
        if not keys.command_held():
            return
        handler = {
            "C": self.copy_selection,
            "X": self.cut_selection,
            "V": self.paste,
            "G": self._show_group_dialog,
        }.get((e.key or "").upper())
        if handler is not None:
            handler()

    def _toast(self, message: str, *, undo: bool = False):
        """Short notice that dismisses itself, optionally offering Undo."""
        if self.page is None:
            return
        self.page.show_dialog(
            ft.SnackBar(
                content=ft.Text(message, color=ft.Colors.ON_SURFACE),
                action=ft.SnackBarAction(
                    label="Undo", text_color=ACCENT, on_click=lambda e: self.undo()
                ) if undo else None,
                bgcolor=ft.Colors.SURFACE_CONTAINER_HIGHEST,
                shape=ft.RoundedRectangleBorder(
                    radius=10, side=ft.BorderSide(1, ft.Colors.OUTLINE_VARIANT)
                ),
                behavior=ft.SnackBarBehavior.FLOATING,
                width=440,
                duration=ft.Duration(milliseconds=3000 if undo else 2500),
            )
        )
