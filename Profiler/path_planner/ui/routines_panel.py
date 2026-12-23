"""Routines tab: the list of routines and their save / autosave / export."""

import flet as ft

from model.history import ActionHistory
from model.serialize import routines_to_json
from model.storage import (
    AUTOSAVE_DELAY_S,
    allocate_file_id,
    delete_routine_file,
    fingerprint_routine,
    is_valid_routine_name,
    list_routine_files,
    load_index,
    parse_routine_file,
    rename_routine_file,
    resolve_routine_path,
    save_index,
    save_routine_file,
)
from theme import ACCENT_BORDER, ACCENT_CONTAINER, green_button, red_button, title_text
from ui.action_list import ActionList
from ui.modes import MODE_ACTIONS, MODE_ROUTINES
from ui.widgets import is_mounted, text_field


class Routine:
    """One editable routine: a name, optional export path, and its action list.

    Persistence:
    - on-disk file ``routines/<file_id>.json`` (typed actions for parsing)
    - in-memory ``history`` for undo/redo (not written to disk)
    """

    def __init__(
        self,
        name: str,
        path: str = "",
        history: ActionHistory | None = None,
        file_id: str | None = None,
    ):
        from model.storage import sanitize_routine_name

        stem = sanitize_routine_name(file_id or name or "routine")
        self.name = stem
        self.path = path
        self.history = history or ActionHistory()
        self.file_id = stem
        self.action_list: ActionList | None = None
        self.dirty = False
        self.saved_fingerprint = ""
        self._autosave_token = 0

    @property
    def actions_doc(self) -> dict:
        if self.action_list is not None:
            return self.action_list.actions_doc
        return self.history.current

    @property
    def history_doc(self) -> dict:
        return self.history.to_json()


class RoutinesPanel:
    def _load_routines_from_disk(self):
        index = load_index()
        loaded: list[Routine] = []
        for path in list_routine_files():
            parsed = parse_routine_file(path)
            if parsed is None:
                continue
            file_id, name, export_path, actions_doc = parsed
            routine = Routine(
                name=name,
                path=export_path,
                history=ActionHistory(actions_doc),
                file_id=file_id,
            )
            loaded.append(routine)

        if not loaded:
            file_id = allocate_file_id(set())
            routine = Routine(file_id, file_id=file_id)
            self.routines = [routine]
            self.selected_routine_index = 0
            self._routine_counter = 1
            self._ensure_action_list(routine)
            self.save_routine(routine, manual=True)
            self._persist_index()
            return

        self.routines = loaded
        selected_id = index.get("selected")
        selected_index = 0
        if selected_id:
            for i, routine in enumerate(self.routines):
                if routine.file_id == selected_id:
                    selected_index = i
                    break
        self.selected_routine_index = selected_index

        max_n = 0
        for routine in self.routines:
            if routine.file_id.startswith("routine_"):
                try:
                    max_n = max(max_n, int(routine.file_id.split("_", 1)[1]))
                except ValueError:
                    pass
        self._routine_counter = max(max_n, int(index.get("next_id") or 1) - 1, len(self.routines))

        for routine in self.routines:
            self._ensure_action_list(routine)
            # Keep on-disk name field synced to the filename stem.
            self.save_routine(routine, manual=False)

    def _persist_index(self):
        save_index(
            selected_file_id=self.selected_routine.file_id if self.routines else None,
            next_id=self._routine_counter + 1,
        )

    def _wire_action_list(self, routine: Routine, action_list: ActionList):
        action_list.on_scene_change = self.on_scene_change
        action_list.on_playback_pose = self._forward_playback_pose
        action_list.on_charts = lambda *state, al=action_list: self._forward_charts(al, *state)
        action_list.on_simulate_capture = self._forward_simulate_capture
        action_list.on_ensure_capture = self.ensure_capture_loaded
        action_list.on_pose_visibility = self._on_action_pose_visibility
        action_list.on_dirty = lambda r=routine: self._on_routine_dirty(r)
        action_list.on_save = lambda r=routine: self.save_routine(r, manual=True)
        action_list.on_export = lambda r=routine: self.export_routine(r)
        action_list.set_routine_name(routine.name)
        action_list.set_dirty(routine.dirty)
        action_list.sync_pose_visibility(self.show_desired, self.show_actual)

    def _ensure_action_list(self, routine: Routine) -> ActionList:
        if routine.action_list is None:
            routine.action_list = ActionList(
                self.page,
                on_scene_change=self.on_scene_change,
                on_playback_pose=self._forward_playback_pose,
                history=routine.history,
                on_dirty=lambda r=routine: self._on_routine_dirty(r),
                on_save=lambda r=routine: self.save_routine(r, manual=True),
                on_export=lambda r=routine: self.export_routine(r),
            )
        self._wire_action_list(routine, routine.action_list)
        return routine.action_list

    def _on_routine_dirty(self, routine: Routine):
        fp = fingerprint_routine(routine)
        routine.dirty = fp != routine.saved_fingerprint
        if routine.action_list is not None:
            routine.action_list.set_dirty(routine.dirty)
        if routine.dirty:
            self._schedule_autosave(routine)

    def _schedule_autosave(self, routine: Routine):
        routine._autosave_token += 1
        token = routine._autosave_token

        async def _run():
            import asyncio

            await asyncio.sleep(AUTOSAVE_DELAY_S)
            if token != routine._autosave_token:
                return
            if not routine.dirty:
                return
            self.save_routine(routine, manual=False)

        self.page.run_task(_run)

    def save_routine(self, routine: Routine | None = None, *, manual: bool = False) -> bool:
        routine = routine or self.selected_routine
        try:
            save_routine_file(routine)
        except OSError:
            if routine.action_list is not None:
                routine.action_list._save_status.value = "Save failed"
                routine.action_list._save_status.color = ft.Colors.RED_400
                if is_mounted(routine.action_list._save_status):
                    routine.action_list._save_status.update()
            return False

        routine.saved_fingerprint = fingerprint_routine(routine)
        routine.dirty = False
        if routine.action_list is not None:
            routine.action_list.set_dirty(False)
            if manual:
                routine.action_list._save_status.value = "Saved"
                routine.action_list._save_status.color = ft.Colors.ON_SURFACE_VARIANT
                if is_mounted(routine.action_list._save_status):
                    routine.action_list._save_status.update()
        self._persist_index()
        return True

    def save_selected_routine(self) -> bool:
        return self.save_routine(self.selected_routine, manual=True)

    def export_routine(self, routine: Routine | None = None):
        """Save, run the parser, and write motion profiles (SD or local fallback)."""
        from model.export import export_routine as run_export

        routine = routine or self.selected_routine
        if not self.save_routine(routine, manual=True):
            self._show_export_result(
                "Export failed",
                "Save failed — export canceled.",
            )
            return

        result = run_export(
            routine,
            code_root=self.code_root,
            sd_card_path=self.sd_card_path,
        )
        if not result.ok:
            title = "Export failed"
        elif result.used_sd_fallback:
            title = "Export complete (SD fallback)"
        else:
            title = "Export complete"
        self._show_export_result(title, result.summary)
        # Refresh UI times after recompute during export.
        if routine.action_list is not None:
            routine.action_list._rebuild_list()
            if routine.action_list.selected is not None:
                routine.action_list.refresh_editor()
            if self.on_scene_change is not None:
                self.on_scene_change()

    def _show_export_result(self, title: str, message: str):
        def close(e):
            self._close_modal()

        self._show_modal(
            title,
            ft.Container(
                width=420,
                content=ft.Text(message, size=13, selectable=True),
            ),
            [ft.OutlinedButton("OK", on_click=close)],
        )

    def _routines_panel(self) -> ft.Control:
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
                    title_text("Routines", size=22),
                    ft.Text(
                        "Stored as JSON in path_planner/routines/. "
                        "Relative paths use the master path from Settings.",
                        size=12,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    ft.Divider(height=1),
                    green_button(
                        "New routine",
                        icon=ft.Icons.ADD,
                        on_click=lambda e: self._add_routine(),
                    ),
                    self._routines_list,
                ],
            ),
        )

    def resolved_path_for(self, routine: Routine):
        """Absolute export path for a routine, using the master code root from settings."""
        return resolve_routine_path(self.code_root, routine.path)

    def _resolved_path_label(self, routine: Routine) -> str:
        resolved = self.resolved_path_for(routine)
        if resolved is not None:
            return f"Resolves to: {resolved}"
        if (routine.path or "").strip():
            return "Set a master path to resolve this relative path."
        return "No export path set."

    def _refresh_resolved_path_labels(self):
        if self.mode != MODE_ROUTINES:
            return
        self._rebuild_routines_panel()
        if is_mounted(self._routines_list):
            self._routines_list.update()

    def _rebuild_routines_panel(self):
        self._routines_list.controls = [
            self._make_routine_card(i, routine) for i, routine in enumerate(self.routines)
        ]

    def _make_routine_card(self, index: int, routine: Routine) -> ft.Control:
        selected = index == self.selected_routine_index
        title = title_text(routine.name or routine.file_id, size=16)

        def select_routine(e, idx=index):
            self._select_routine(idx)

        def name_change(e):
            # Allow free typing; clear any prior validation error.
            if e.control.error:
                e.control.error = None
                if is_mounted(e.control):
                    e.control.update()

        def name_blur(e, r=routine, idx=index):
            raw = (e.control.value or "").strip()
            if raw == r.name:
                e.control.error = None
                if is_mounted(e.control):
                    e.control.update()
                return

            error = None
            if not is_valid_routine_name(raw):
                error = "Letters, numbers, _ and - only (no spaces or periods)."
            else:
                taken = {x.file_id for x in self.routines if x is not r}
                if raw in taken:
                    error = "That name is already in use."

            if error is not None:
                e.control.value = r.name
                e.control.error = error
                if is_mounted(e.control):
                    e.control.update()
                return

            if not self._rename_routine(r, raw):
                e.control.value = r.name
                e.control.error = "Could not rename routine file."
                if is_mounted(e.control):
                    e.control.update()
                return

            e.control.value = r.name
            e.control.error = None
            title.value = r.name
            file_label.value = f"File: routines/{r.file_id}.json"
            if is_mounted(e.control):
                e.control.update()
            if is_mounted(title):
                title.update()
            if is_mounted(file_label):
                file_label.update()
            if idx == self.selected_routine_index and r.action_list is not None:
                r.action_list.set_routine_name(r.name)

        def path_change(e, r=routine):
            r.path = e.control.value or ""
            resolved_label.value = self._resolved_path_label(r)
            if is_mounted(resolved_label):
                resolved_label.update()
            self._on_routine_dirty(r)

        def delete_routine(e, idx=index):
            self._confirm_delete_routine(idx)

        header = ft.Row(
            alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
            controls=[
                title,
                ft.IconButton(
                    icon=ft.Icons.DELETE_OUTLINE,
                    icon_color=ft.Colors.RED_400,
                    icon_size=20,
                    tooltip="Delete routine",
                    disabled=len(self.routines) <= 1,
                    on_click=delete_routine,
                ),
            ],
        )

        file_label = ft.Text(
            f"File: routines/{routine.file_id}.json",
            size=11,
            color=ft.Colors.ON_SURFACE_VARIANT,
        )
        resolved_label = ft.Text(
            self._resolved_path_label(routine),
            size=11,
            color=ft.Colors.ON_SURFACE_VARIANT,
        )

        return ft.Container(
            padding=12,
            border_radius=10,
            bgcolor=ACCENT_CONTAINER if selected else ft.Colors.SURFACE_CONTAINER_HIGHEST,
            border=ft.Border.all(2 if selected else 1, ACCENT_BORDER if selected else ft.Colors.OUTLINE_VARIANT),
            on_click=select_routine,
            content=ft.Column(
                spacing=10,
                tight=True,
                controls=[
                    header,
                    text_field(
                        "Name",
                        routine.name,
                        name_change,
                        on_blur=name_blur,
                    ),
                    ft.Text(
                        "Letters, numbers, _ and - only (no spaces or periods).",
                        size=11,
                        color=ft.Colors.ON_SURFACE_VARIANT,
                    ),
                    text_field("Relative path", routine.path, path_change),
                    resolved_label,
                    file_label,
                ],
            ),
        )

    def _rename_routine(self, routine: Routine, new_name: str) -> bool:
        """Set routine name == file stem; rename the JSON file when it changes."""
        if not is_valid_routine_name(new_name):
            return False
        existing = {r.file_id for r in self.routines if r is not routine}
        if new_name in existing:
            return False
        if new_name == routine.file_id:
            routine.name = new_name
            return True

        old_id = routine.file_id
        try:
            rename_routine_file(old_id, new_name)
        except OSError:
            return False

        routine.file_id = new_name
        routine.name = new_name
        self.save_routine(routine, manual=False)
        self._persist_index()
        return True

    def routines_document(self) -> dict:
        """Routines list JSON (metadata + current actions); history is separate."""
        return routines_to_json(self.routines, self.selected_routine_index)

    def histories_document(self) -> dict:
        """Per-routine undo/redo JSON, keyed by routine name/index."""
        return {
            "version": 1,
            "histories": [
                {
                    "name": routine.name,
                    "history": routine.history_doc,
                }
                for routine in self.routines
            ],
        }

    def _select_routine(self, index: int):
        if index < 0 or index >= len(self.routines):
            return
        if index == self.selected_routine_index:
            self._rebuild_routines_panel()
            if is_mounted(self._routines_list):
                self._routines_list.update()
            return

        previous = self.routines[self.selected_routine_index]
        if previous.action_list is not None:
            previous.action_list.stop_playback()
            if previous.dirty:
                self.save_routine(previous, manual=False)
        self.selected_routine_index = index
        self._ensure_action_list(self.selected_routine)
        self._persist_index()
        self._rebuild_routines_panel()
        if is_mounted(self._routines_list):
            self._routines_list.update()
        if self.on_scene_change is not None:
            self.on_scene_change()
        if self.on_playback_pose is not None:
            self.on_playback_pose(None)

    def _add_routine(self):
        current = self.action_list
        if current is not None:
            current.stop_playback()
            if self.selected_routine.dirty:
                self.save_routine(self.selected_routine, manual=False)

        existing = {r.file_id for r in self.routines}
        self._routine_counter += 1
        file_id = allocate_file_id(existing)
        routine = Routine(file_id, file_id=file_id)
        self._ensure_action_list(routine)
        self.routines.append(routine)
        self.selected_routine_index = len(self.routines) - 1
        self.save_routine(routine, manual=True)
        self._persist_index()
        self._rebuild_routines_panel()
        if is_mounted(self._routines_list):
            self._routines_list.update()
        if self.on_scene_change is not None:
            self.on_scene_change()
        if self.on_playback_pose is not None:
            self.on_playback_pose(None)

    def _confirm_delete_routine(self, index: int):
        if len(self.routines) <= 1 or index < 0 or index >= len(self.routines):
            return

        routine = self.routines[index]

        def cancel(e):
            self._close_modal()

        def confirm(e):
            self._close_modal()
            delete_routine_file(routine.file_id)
            self.routines.pop(index)
            if self.selected_routine_index >= len(self.routines):
                self.selected_routine_index = len(self.routines) - 1
            elif self.selected_routine_index > index:
                self.selected_routine_index -= 1
            self._ensure_action_list(self.selected_routine)
            self._persist_index()
            self._rebuild_routines_panel()
            if self.mode == MODE_ROUTINES and is_mounted(self._routines_list):
                self._routines_list.update()
            elif self.mode == MODE_ACTIONS:
                self._show_mode(MODE_ACTIONS)
            if self.on_scene_change is not None:
                self.on_scene_change()

        self._show_modal(
            "Delete routine?",
            ft.Container(
                width=300,
                content=ft.Text(
                    f'Remove "{routine.name}" and delete routines/{routine.file_id}.json?'
                ),
            ),
            [
                ft.OutlinedButton("Cancel", on_click=cancel),
                red_button("Delete", on_click=confirm),
            ],
        )
