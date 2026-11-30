"""Modifier keys currently held down.

Flet's page keyboard event skips bare modifier presses, and click events carry
no modifier state, so shift-click relies on a KeyboardListener feeding this.

Key-ups are easy to miss (field gestures, window blur), which would leave Shift
"stuck". ``clear`` / ``sync_modifiers`` and family-wide modifier ``key_up``
recover from that.
"""

_held: set[str] = set()

_MODIFIER_PREFIXES = ("Shift", "Meta", "Control", "Alt")


def key_down(key: str) -> None:
    _held.add(key or "")


def key_up(key: str) -> None:
    key = key or ""
    _held.discard(key)
    # Down/up may disagree on the label ("Shift" vs "Shift Left").
    for prefix in _MODIFIER_PREFIXES:
        if key == prefix or key.startswith(prefix):
            for held in list(_held):
                if held == prefix or held.startswith(prefix):
                    _held.discard(held)
            break


def clear() -> None:
    """Drop all tracked keys — used when focus is lost or a gesture ate key-ups."""
    _held.clear()


def clear_modifiers() -> None:
    """Drop only modifier keys; leaves letter keys alone."""
    for held in list(_held):
        if any(held == p or held.startswith(p) for p in _MODIFIER_PREFIXES):
            _held.discard(held)


def sync_modifiers(*, shift: bool, ctrl: bool = False, alt: bool = False, meta: bool = False) -> None:
    """Reconcile tracked modifiers with flags from a page keyboard event."""
    _set_prefix("Shift", shift)
    _set_prefix("Control", ctrl)
    _set_prefix("Alt", alt)
    _set_prefix("Meta", meta)


def _set_prefix(prefix: str, down: bool) -> None:
    if down:
        if not any(k == prefix or k.startswith(prefix) for k in _held):
            _held.add(prefix)
        return
    for held in list(_held):
        if held == prefix or held.startswith(prefix):
            _held.discard(held)


def _held_with_prefix(prefix: str) -> bool:
    return any(key == prefix or key.startswith(prefix) for key in _held)


def shift_held() -> bool:
    return _held_with_prefix("Shift")


def alt_held() -> bool:
    """⌥ on macOS."""
    return _held_with_prefix("Alt")


def command_held() -> bool:
    """⌘ on macOS, Ctrl elsewhere."""
    return _held_with_prefix("Meta") or _held_with_prefix("Control")
