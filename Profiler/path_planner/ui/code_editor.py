"""Rust code box with syntax highlighting, smart indentation and bracket pairing."""

import re

import flet as ft

from theme import ACCENT_BORDER, MONO_FONT
from ui.widgets import is_mounted


# One indent level inserted by Tab / newline in the action code box.
_INDENT = "\t"


_BRACKET_PAIRS = {"(": ")", "[": "]", "{": "}"}


def _leading_whitespace(line: str) -> str:
    index = 0
    while index < len(line) and line[index] in " \t":
        index += 1
    return line[:index]


def _indent_levels(whitespace: str) -> int:
    """Count indent levels. A tab or four spaces is one level."""
    levels = 0
    index = 0
    while index < len(whitespace):
        if whitespace[index] == "\t":
            levels += 1
            index += 1
        elif whitespace.startswith("    ", index):
            levels += 1
            index += 4
        else:
            break
    return levels


def _indent_text(levels: int) -> str:
    return _INDENT * max(0, levels)


def _previous_nonempty_line(text: str, line_start: int) -> str | None:
    """Return the previous line that contains non-whitespace, if any."""
    cursor = line_start
    while cursor > 0:
        prev_end = cursor - 1
        prev_start = text.rfind("\n", 0, prev_end) + 1
        line = text[prev_start:prev_end]
        if line.strip():
            return line
        cursor = prev_start
    return None


def _smart_indent(text: str, line_start: int) -> str:
    """Indent a line should have, based on the previous non-empty line."""
    previous = _previous_nonempty_line(text, line_start)
    if previous is None:
        return ""
    levels = _indent_levels(_leading_whitespace(previous))
    if previous.rstrip().endswith(("{", "(", "[")):
        levels += 1
    return _indent_text(levels)


def _line_bounds(text: str, index: int) -> tuple[int, int]:
    index = max(0, min(index, len(text)))
    start = text.rfind("\n", 0, index) + 1
    end = text.find("\n", index)
    if end < 0:
        end = len(text)
    return start, end


def _diff_cursor(old: str, new: str) -> int | None:
    """Caret after a one-character insert or delete, found by diffing."""
    if abs(len(new) - len(old)) != 1:
        return None
    prefix = 0
    limit = min(len(old), len(new))
    while prefix < limit and old[prefix] == new[prefix]:
        prefix += 1
    return prefix + 1 if len(new) > len(old) else prefix


def transform_code_edit(old: str, new: str, cursor: int | None) -> tuple[str, int] | None:
    """Autocomplete brackets and indent after a single-character edit.

    Returns ``(text, caret)`` when the edit should be rewritten, or ``None``
    to keep ``new`` as typed. ``cursor`` is the caret after the edit; when it
    is missing or does not match the edit (a stale selection), the edit
    position is found by diffing instead.
    """
    if cursor is not None:
        cursor = max(0, min(int(cursor), len(new)))
        if _edit_matches(old, new, cursor):
            return _transform_at(old, new, cursor)
    fallback = _diff_cursor(old, new)
    if fallback is None:
        return None
    return _transform_at(old, new, fallback)


def _edit_matches(old: str, new: str, cursor: int) -> bool:
    if len(new) == len(old) + 1:
        return cursor > 0 and new[: cursor - 1] + new[cursor:] == old
    if len(new) == len(old) - 1:
        return cursor <= len(old) - 1 and new[:cursor] + old[cursor] + new[cursor:] == old
    return False


def _transform_at(old: str, new: str, cursor: int) -> tuple[str, int] | None:
    if len(new) == len(old) + 1 and cursor > 0 and new[: cursor - 1] + new[cursor:] == old:
        typed = new[cursor - 1]
        closer = _BRACKET_PAIRS.get(typed)
        if closer is not None:
            return new[:cursor] + closer + new[cursor:], cursor
        if typed in _BRACKET_PAIRS.values() and cursor < len(new) and new[cursor] == typed:
            # The closer was already inserted; step over it instead of doubling it.
            return new[: cursor - 1] + new[cursor:], cursor
        if typed == "\n":
            return _indent_after_newline(new, cursor)
        return None

    if (
        len(new) == len(old) - 1
        and cursor <= len(old) - 1
        and new[:cursor] + old[cursor] + new[cursor:] == old
    ):
        deleted = old[cursor]
        closer = _BRACKET_PAIRS.get(deleted)
        if closer is not None and cursor < len(new) and new[cursor] == closer:
            return new[:cursor] + new[cursor + 1 :], cursor
    return None


def _indent_after_newline(text: str, cursor: int) -> tuple[str, int]:
    """``cursor`` sits just after the newline that was inserted."""
    line_start = text.rfind("\n", 0, cursor - 1) + 1
    previous = text[line_start : cursor - 1]
    levels = _indent_levels(_leading_whitespace(previous))
    opened = previous.rstrip().endswith(("{", "(", "["))
    if opened:
        levels += 1
    indent = _indent_text(levels)
    rest = text[cursor:]
    if opened and rest[:1] in {")", "]", "}"}:
        outer = _indent_text(levels - 1)
        updated = text[:cursor] + indent + "\n" + outer + rest
        return updated, cursor + len(indent)
    updated = text[:cursor] + indent + rest
    return updated, cursor + len(indent)


def apply_tab_edit(text: str, cursor: int, *, shift: bool) -> tuple[str, int]:
    """Insert or remove one indent level at the caret's line."""
    cursor = max(0, min(int(cursor), len(text)))
    line_start, line_end = _line_bounds(text, cursor)
    line = text[line_start:line_end]
    column = cursor - line_start
    whitespace = _leading_whitespace(line)
    body = line[len(whitespace) :]
    levels = _indent_levels(whitespace)

    if shift:
        if levels <= 0:
            return text, cursor
        new_ws = _indent_text(levels - 1)
    elif column <= len(whitespace):
        target = _indent_levels(_smart_indent(text, line_start))
        if levels >= target:
            target = levels + 1
        new_ws = _indent_text(target)
    else:
        updated = text[:cursor] + _INDENT + text[cursor:]
        return updated, cursor + len(_INDENT)

    new_line = new_ws + body
    updated = text[:line_start] + new_line + text[line_end:]
    if column <= len(whitespace):
        new_cursor = line_start + len(new_ws)
    else:
        new_cursor = line_start + len(new_ws) + (column - len(whitespace))
    return updated, new_cursor


_CODE_SIZE = 13


_CODE_PADDING = 12


# Flutter's editable text reserves cursor width + a 1px gap at line ends.
_CARET_MARGIN = 3


# Desktop's compact visual density pulls the TextField's text up by this much
# relative to its content padding; the highlight layer has to match.
_FIELD_DENSITY_SHIFT = 4


_CODE_LINE_RATIO = 1.35


_CODE_LINE_HEIGHT = _CODE_SIZE * _CODE_LINE_RATIO


CODE_DEFAULT = "#D4D4D4"


CODE_KEYWORD = "#569CD6"


CODE_CONTROL = "#C586C0"


CODE_FUNCTION = "#DCDCAA"


CODE_TYPE = "#4EC9B0"


CODE_FIELD = "#9CDCFE"


CODE_NUMBER = "#B5CEA8"


CODE_STRING = "#CE9178"


CODE_COMMENT = "#6A9955"


CODE_HINT = ft.Colors.with_opacity(0.32, ft.Colors.ON_SURFACE)


_KEYWORDS = {
    "let", "mut", "fn", "async", "move", "pub", "use", "ref", "const", "static",
    "struct", "enum", "impl", "trait", "as", "in", "where", "self", "Self",
    "true", "false", "crate", "super", "mod", "type", "unsafe", "dyn",
}


_CONTROL_KEYWORDS = {
    "if", "else", "for", "while", "loop", "match", "return", "await", "break", "continue",
}


_TOKEN_RE = re.compile(
    r"(?P<comment>//[^\n]*|/\*[\s\S]*?(?:\*/|$))"
    r"|(?P<string>\"(?:\\.|[^\"\\])*\"?)"
    r"|(?P<number>\b\d[\d_]*(?:\.\d[\d_]*)?(?:[eE][+-]?\d+)?(?:[iuf](?:8|16|32|64|128|size))?\b)"
    r"|(?P<ident>[A-Za-z_]\w*)"
)


def _ident_color(code: str, start: int, end: int, word: str) -> str:
    if word in _CONTROL_KEYWORDS:
        return CODE_CONTROL
    if word in _KEYWORDS:
        return CODE_KEYWORD
    rest = code[end:].lstrip(" \t")
    if rest.startswith("!"):
        return CODE_FUNCTION
    if rest.startswith("(") or rest.startswith("::<"):
        return CODE_FUNCTION
    if word[0].isupper():
        return CODE_TYPE
    if code[:start].rstrip(" \t").endswith("."):
        return CODE_FIELD
    return CODE_DEFAULT


def highlight_code(code: str) -> list[tuple[str, str]]:
    """Split Rust-like code into ``(text, color)`` runs for syntax coloring."""
    runs: list[tuple[str, str]] = []

    def push(text: str, color: str):
        if not text:
            return
        if runs and runs[-1][1] == color:
            runs[-1] = (runs[-1][0] + text, color)
        else:
            runs.append((text, color))

    pos = 0
    for match in _TOKEN_RE.finditer(code):
        push(code[pos : match.start()], CODE_DEFAULT)
        kind = match.lastgroup
        text = match.group()
        if kind == "comment":
            color = CODE_COMMENT
        elif kind == "string":
            color = CODE_STRING
        elif kind == "number":
            color = CODE_NUMBER
        else:
            color = _ident_color(code, match.start(), match.end(), text)
        push(text, color)
        pos = match.end()
    push(code[pos:], CODE_DEFAULT)
    return runs


class CodeEditor:
    """Monospace code box with syntax coloring, bracket autocomplete and Tab indenting.

    Flutter text fields cannot color individual characters, so the field's
    own text is transparent and a colored copy is drawn underneath it.

    ``on_edit(commit)`` fires after each edit; ``commit`` is True on blur / Tab.
    """

    def __init__(self, get_text, set_text, on_edit, *, hint: str = "", min_lines: int = 8, max_lines: int = 16):
        self._get_text = get_text
        self._set_text = set_text
        self._on_edit = on_edit
        self.hint = hint
        self.min_lines = min_lines
        self.max_lines = max_lines
        self.on_focus = None
        self.field: ft.TextField | None = None
        self._highlight: ft.Text | None = None
        self._frame: ft.Container | None = None
        self._scroller: ft.Column | None = None
        self.focused = False
        self._blur_at = 0.0
        self._tab_at = 0.0
        self._suppress = False
        self._last_text = get_text()
        self._caret = len(self._last_text)
        self._pending_caret: int | None = None
        self._pending_token = None

    def _store(self, text: str):
        self._last_text = text
        self._set_text(text)

    def is_active(self) -> bool:
        """Focused, or blurred just now by the Tab key that is being handled."""
        import time

        if self.field is None or not is_mounted(self.field):
            return False
        return self.focused or (time.monotonic() - self._blur_at) < 0.5

    def _spans(self, text: str) -> list[ft.TextSpan]:
        return [ft.TextSpan(run, style=ft.TextStyle(color=color)) for run, color in highlight_code(text)]

    def _box_height(self, text: str) -> float | None:
        """Cap the box at ``max_lines``; past that it scrolls."""
        if text.count("\n") + 1 <= self.max_lines:
            return None
        return self.max_lines * _CODE_LINE_HEIGHT + 2 * _CODE_PADDING

    def _refresh_highlight(self, text: str):
        if self._highlight is not None:
            self._highlight.spans = self._spans(text)
            if is_mounted(self._highlight):
                self._highlight.update()
        if self._scroller is not None:
            height = self._box_height(text)
            if self._scroller.height != height:
                self._scroller.height = height
                if is_mounted(self._scroller):
                    self._scroller.update()

    def _set_frame_focus(self, focused: bool):
        if self._frame is None:
            return
        self._frame.border = ft.Border.all(1.5, ACCENT_BORDER if focused else ft.Colors.OUTLINE)
        if is_mounted(self._frame):
            self._frame.update()

    def _apply(self, field: ft.TextField, text: str, caret: int):
        """Replace the text and place the caret.

        When the value changes, Flutter moves the caret to the end and reports
        that back, which overwrites any caret sent alongside the value. So the
        caret is sent only after that report arrives (or a short timeout).
        """
        field.value = text
        field.selection = None
        if is_mounted(field):
            field.update()
        self._refresh_highlight(text)
        if caret >= len(text):
            self._pending_caret = None
            return
        self._pending_caret = caret
        token = object()
        self._pending_token = token

        async def fallback():
            import asyncio

            await asyncio.sleep(0.2)
            if self._pending_token is token and self._pending_caret is not None:
                self._send_caret(field)

        if field.page is not None:
            field.page.run_task(fallback)

    def _send_caret(self, field: ft.TextField):
        caret = self._pending_caret
        self._pending_caret = None
        if caret is None or not is_mounted(field):
            return
        self._caret = caret
        field.selection = ft.TextSelection(base_offset=caret, extent_offset=caret)
        field.update()

    def _handle_focus(self, e):
        self.focused = True
        self._set_frame_focus(True)
        if self.on_focus is not None:
            self.on_focus(self)

    def _handle_blur(self, e):
        import time

        now = time.monotonic()
        self._blur_at = now
        # Tab moves focus before Python runs; ignore that blur so it cannot
        # revert the indent we just inserted.
        if self._suppress or now - self._tab_at < 0.3:
            return
        self.focused = False
        self._set_frame_focus(False)
        self._store(e.control.value or "")
        self._on_edit(True)

    def _handle_selection(self, e):
        if self._pending_caret is not None:
            # This is Flutter reporting the caret it jumped to the end.
            self._send_caret(e.control)
            return
        selection = e.control.selection
        if selection is not None and selection.is_valid:
            self._caret = selection.extent_offset

    def _handle_change(self, e):
        new = e.control.value or ""
        if self._suppress:
            self._store(new)
            self._refresh_highlight(new)
            return

        selection = e.control.selection
        cursor = None
        if selection is not None and selection.is_valid:
            cursor = selection.end
        updated = transform_code_edit(self._last_text, new, cursor)
        if updated is None:
            self._store(new)
            if cursor is not None:
                self._caret = cursor
            self._refresh_highlight(new)
            self._on_edit(False)
            return

        text, caret = updated
        self._suppress = True
        try:
            self._store(text)
            self._caret = caret
            self._apply(e.control, text, caret)
        finally:
            self._suppress = False
        self._on_edit(False)

    def build(self) -> ft.Control:
        text = self._get_text()
        self._last_text = text
        self._caret = len(text)
        self.focused = False
        # Both layers must share identical metrics (the field otherwise inherits
        # the theme's letter spacing and line height) or the caret drifts.
        code_style = ft.TextStyle(
            font_family=MONO_FONT,
            weight=ft.FontWeight.W_600,
            size=_CODE_SIZE,
            height=_CODE_LINE_RATIO,
            letter_spacing=0,
            word_spacing=0,
        )
        padding = ft.Padding.all(_CODE_PADDING)

        self._highlight = ft.Text(
            spans=self._spans(text),
            style=code_style,
            color=CODE_DEFAULT,
        )
        self.field = ft.TextField(
            value=text,
            multiline=True,
            min_lines=self.min_lines,
            text_size=_CODE_SIZE,
            text_style=code_style,
            color=ft.Colors.TRANSPARENT,
            cursor_color=ft.Colors.ON_SURFACE,
            hint_text=self.hint or None,
            hint_style=ft.TextStyle(
                font_family=MONO_FONT,
                size=_CODE_SIZE,
                height=_CODE_LINE_RATIO,
                letter_spacing=0,
                color=CODE_HINT,
            ),
            content_padding=padding,
            border=ft.InputBorder.NONE,
            autocorrect=False,
            enable_suggestions=False,
            smart_dashes_type=False,
            smart_quotes_type=False,
            capitalization=ft.TextCapitalization.NONE,
            on_change=self._handle_change,
            on_focus=self._handle_focus,
            on_blur=self._handle_blur,
            on_selection_change=self._handle_selection,
        )
        layers = ft.Stack(
            expand=True,
            fit=ft.StackFit.PASS_THROUGH,
            controls=[
                ft.Container(
                    padding=ft.Padding.only(
                        left=_CODE_PADDING,
                        top=_CODE_PADDING - _FIELD_DENSITY_SHIFT,
                        right=_CODE_PADDING + _CARET_MARGIN,
                        bottom=_CODE_PADDING,
                    ),
                    content=self._highlight,
                ),
                self.field,
            ],
        )
        self._scroller = ft.Column(
            spacing=0,
            scroll=ft.ScrollMode.AUTO,
            height=self._box_height(text),
            controls=[ft.Row(spacing=0, controls=[layers])],
        )
        self._frame = ft.Container(
            border_radius=6,
            border=ft.Border.all(1.5, ft.Colors.OUTLINE),
            bgcolor=ft.Colors.with_opacity(0.25, ft.Colors.BLACK),
            content=self._scroller,
        )
        return self._frame

    def handle_tab(self, shift: bool):
        """Rewrite the indent and pull focus back onto the box.

        Tab moves focus before Python sees the key, so this runs after the
        field blurs and then focuses it again.
        """
        import time

        field = self.field
        if field is None:
            return
        text = field.value if field.value is not None else self._get_text()
        text = text or ""
        cursor = self._caret
        selection = field.selection
        if selection is not None and selection.is_valid:
            cursor = selection.end
        cursor = max(0, min(cursor, len(text)))
        new_text, new_cursor = apply_tab_edit(text, cursor, shift=shift)

        self._tab_at = time.monotonic()
        self._suppress = True
        self._store(new_text)
        self._caret = new_cursor

        async def finish():
            try:
                await field.focus()
                self._apply(field, new_text, new_cursor)
            finally:
                self._suppress = False
                self.focused = True
                self._set_frame_focus(True)

        if field.page is not None:
            field.page.run_task(finish)
        else:
            field.value = new_text
            self._suppress = False
        self._on_edit(True)
