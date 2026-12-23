"""Small shared controls: text / number fields, list rows, right-click menus."""

import flet as ft

from model.motion import clamp_field_coord
from theme import ACCENT_BORDER, MONO_TEXT_STYLE, RED_LIGHT, title_text


TITLE_SIZE_LIST = 20


TITLE_SIZE_EDITOR = 18


TITLE_SIZE_SECTION = 16


LEFT_PANEL_WIDTH = 280


EASE_ANIM = ft.Animation(300, ft.AnimationCurve.EASE_IN_OUT)


def is_mounted(control) -> bool:
    try:
        return control.page is not None
    except RuntimeError:
        return False


def text_field(
    label: str,
    value: str,
    on_change,
    width: float | None = None,
    on_blur=None,
) -> ft.TextField:
    return ft.TextField(
        label=label,
        value=value,
        on_change=on_change,
        on_blur=on_blur,
        width=width,
        text_size=13,
        text_style=MONO_TEXT_STYLE,
        border=ft.InputBorder.OUTLINE,
        border_width=1.5,
        border_color=ft.Colors.OUTLINE,
        focused_border_width=2,
        focused_border_color=ACCENT_BORDER,
    )


def format_num(value: float) -> str:
    if value == int(value):
        return str(int(value))
    return f"{value:g}"


def num_field(
    label: str,
    value: float,
    on_apply,
    width: float = 92,
    clamp_field: bool = False,
    on_commit=None,
) -> ft.TextField:
    """Keep the field blank while editing; treat empty as 0 on blur."""
    commit = on_commit or on_apply

    def handle_change(e):
        raw = (e.control.value or "").strip()
        if raw in ("", "-", ".", "-."):
            return
        try:
            v = float(raw)
        except ValueError:
            return
        if clamp_field:
            v = clamp_field_coord(v)
        on_apply(v)

    def handle_blur(e):
        raw = (e.control.value or "").strip()
        if raw in ("", "-", ".", "-."):
            e.control.value = "0"
            commit(0.0)
        else:
            try:
                v = float(raw)
            except ValueError:
                e.control.value = "0"
                commit(0.0)
            else:
                if clamp_field:
                    v = clamp_field_coord(v)
                e.control.value = format_num(v)
                commit(v)
        if is_mounted(e.control):
            e.control.update()

    return ft.TextField(
        label=label,
        value=format_num(value),
        on_change=handle_change,
        on_blur=handle_blur,
        width=width,
        text_size=13,
        text_style=MONO_TEXT_STYLE,
        border=ft.InputBorder.OUTLINE,
        border_width=1.5,
        border_color=ft.Colors.OUTLINE,
        focused_border_width=2,
        focused_border_color=ACCENT_BORDER,
    )


def tag_line(label: str, value: str, size: int = 12, muted: bool = False) -> ft.Text:
    value_style = ft.TextStyle(
        size=size,
        color=ft.Colors.ON_SURFACE_VARIANT if muted else None,
    )
    return ft.Text(
        spans=[
            ft.TextSpan(f"{label}: ", style=ft.TextStyle(weight=ft.FontWeight.BOLD, size=size)),
            ft.TextSpan(value, style=value_style),
        ],
    )


def section_title(text: str, size: int) -> ft.Column:
    return ft.Column(
        spacing=8,
        tight=True,
        controls=[
            title_text(text, size=size),
            ft.Divider(height=1),
        ],
    )


LIST_CARD_PADDING = ft.Padding.symmetric(horizontal=10, vertical=6)


def time_label(ms: float) -> ft.Text:
    return ft.Text(f"{ms:.0f} ms", size=12, color=ft.Colors.ON_SURFACE_VARIANT)


def compact_icon_button(icon, *, color, tooltip: str, on_click, disabled: bool = False) -> ft.IconButton:
    return ft.IconButton(
        icon=icon,
        icon_color=color,
        icon_size=18,
        padding=4,
        visual_density=ft.VisualDensity.COMPACT,
        tooltip=tooltip,
        disabled=disabled,
        on_click=on_click,
    )


def list_row(action, card: ft.Control, *, reorderable: bool, delete_tooltip: str) -> ft.Row:
    """Drag handle + card + delete button, laid out as one action-list entry."""
    controls: list[ft.Control] = []
    if reorderable:
        controls.append(
            ft.ReorderableDragHandle(
                content=ft.Icon(ft.Icons.DRAG_HANDLE, size=20, color=ft.Colors.ON_SURFACE_VARIANT),
            )
        )
    controls.append(card)
    if action.deletable:
        controls.append(
            compact_icon_button(
                ft.Icons.DELETE_OUTLINE,
                color=RED_LIGHT,
                tooltip=delete_tooltip,
                on_click=lambda e: action._handle_delete(e),
            )
        )
    return ft.Row(
        key=action.key,
        spacing=4,
        opacity=0.55 if action._dragging else 1.0,
        vertical_alignment=ft.CrossAxisAlignment.CENTER,
        controls=controls,
    )


class TextFocus:
    """The editor text field holding keyboard focus; list shortcuts yield to it."""

    field: ft.TextField | None = None


def track_text_focus(control) -> None:
    """Wrap on_focus / on_blur of every TextField under ``control`` (idempotent)."""
    if isinstance(control, ft.TextField):
        if getattr(control.on_focus, "_tracks_text_focus", False):
            return
        inner_focus, inner_blur = control.on_focus, control.on_blur

        def on_focus(e, field=control):
            TextFocus.field = field
            if inner_focus is not None:
                inner_focus(e)

        def on_blur(e, field=control):
            if TextFocus.field is field:
                TextFocus.field = None
            if inner_blur is not None:
                inner_blur(e)

        on_focus._tracks_text_focus = True
        control.on_focus, control.on_blur = on_focus, on_blur
        return
    for attr in ("content", "controls"):
        child = getattr(control, attr, None)
        for c in child if isinstance(child, list) else [child]:
            if isinstance(c, ft.Control):
                track_text_focus(c)


def menu_item(
    label: str, icon, data, shortcut: str | None, disabled: bool, danger: bool = False
) -> ft.PopupMenuItem:
    color = ft.Colors.RED_400 if danger and not disabled else None
    text = ft.Text(label, size=13, color=color)
    if danger:
        icon = ft.Icon(icon, color=color)
    if shortcut:
        content = ft.Row(
            width=190,
            alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
            controls=[text, ft.Text(shortcut, size=12, color=ft.Colors.ON_SURFACE_VARIANT)],
        )
    else:
        content = text
    return ft.PopupMenuItem(content=content, icon=icon, height=36, disabled=disabled, data=data)


def delete_entry(count: int, disabled: bool) -> tuple:
    label = f"Delete {count} items" if count > 1 else "Delete"
    return (label, ft.Icons.DELETE_OUTLINE, ("delete",), None, disabled, True)


class Submenu(tuple):
    """Menu spec entry that reveals ``entries`` (same tuples as ``ListMenu.sync``) on hover."""

    def __new__(cls, label: str, icon, entries: list):
        return super().__new__(cls, (label, icon, tuple(entries)))


def submenu_entry(entry, on_choose) -> ft.Control:
    if entry is None:
        return ft.Divider(height=1)
    label, icon, data, _shortcut, disabled = entry[:5]
    return ft.MenuItemButton(
        content=ft.Text(label, size=13),
        leading=ft.Icon(icon, size=20),
        disabled=disabled,
        style=ft.ButtonStyle(padding=ft.Padding.symmetric(horizontal=12)),
        on_click=lambda e: on_choose(data),
    )


class ListMenu:
    """Right-click menu around a list card.

    ``sync`` takes ``(label, icon, data, shortcut, disabled[, danger])`` tuples
    (None for a divider, ``Submenu`` for a hover submenu) and only replaces the items
    when they change, so a rebuild while the menu is open keeps the item ids the open
    menu reports.
    """

    def __init__(self, content: ft.Control, *, expand: bool, on_choose):
        self._spec: tuple | None = None
        self._on_choose = on_choose
        self.control = ft.ContextMenu(expand=expand, content=content, on_select=self._select)

    def sync(self, spec: list) -> None:
        spec = tuple(spec)
        if spec == self._spec:
            return
        self._spec = spec
        self.control.secondary_items = [self._build_item(entry) for entry in spec]
        if is_mounted(self.control):
            self.control.update()

    def _build_item(self, entry) -> ft.PopupMenuItem:
        if entry is None:
            return ft.PopupMenuItem()
        if not isinstance(entry, Submenu):
            return menu_item(*entry)
        label, icon, entries = entry
        return ft.PopupMenuItem(
            height=36,
            padding=ft.Padding.all(0),
            content=ft.SubmenuButton(
                content=ft.Text(label, size=13),
                leading=ft.Icon(icon, size=20),
                trailing=ft.Icon(ft.Icons.CHEVRON_RIGHT, size=18),
                expand=True,
                style=ft.ButtonStyle(padding=ft.Padding.symmetric(horizontal=12)),
                menu_style=ft.MenuStyle(alignment=ft.Alignment.TOP_RIGHT),
                controls=[submenu_entry(e, self._choose_nested) for e in entries],
            ),
        )

    def _choose_nested(self, data) -> None:
        # Submenu clicks don't close the outer popup; emptying its items does.
        # Leave them empty here — the next ``sync`` (from the list rebuild) restores them.
        self.control.secondary_items = []
        self._spec = None
        if is_mounted(self.control):
            self.control.update()
        self._on_choose(data)

    def _select(self, e: ft.ContextMenuSelectEvent):
        items = self.control.secondary_items
        chosen = next(
            (it for it in items if e.item_id is not None and getattr(it, "_i", None) == e.item_id),
            None,
        )
        if chosen is None and e.item_index is not None and 0 <= e.item_index < len(items):
            chosen = items[e.item_index]
        if chosen is not None and chosen.data is not None:
            self._on_choose(chosen.data)
