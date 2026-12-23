import flet as ft

BACKGROUND = "#000000"
PANEL = "#0A0A0A"
CARD = "#111111"
CARD_HOVER = "#181818"
BORDER = "#242424"
BORDER_STRONG = "#3A3A3A"
TEXT = "#FFFFFF"
MUTED = "#8C8C8C"

# White is the everyday accent; blue marks the controls that matter most.
ACCENT = "#FFFFFF"
ACCENT_LIGHT = "#BFBFBF"
ACCENT_CONTAINER = "#1C1C1C"
ACCENT_BORDER = "#E6E6E6"

BLUE = "#2857C9"
BLUE_HOVER = "#2149AD"
BLUE_LIGHT = "#5B82E0"
GREEN = "#16A34A"
GREEN_HOVER = "#15803D"
GREEN_LIGHT = "#4ADE80"
RED = "#DC2626"
RED_HOVER = "#B91C1C"
RED_LIGHT = "#EF4444"

MONO_FONT = "JetBrains Mono SemiBold"
MONO_TEXT_STYLE = ft.TextStyle(font_family=MONO_FONT, weight=ft.FontWeight.W_600)

TITLE_FONT = "Space Grotesk"

PANEL_RADIUS = 10
CARD_RADIUS = 8


def _filled_style(color: str, hover: str) -> ft.ButtonStyle:
    return ft.ButtonStyle(
        bgcolor={ft.ControlState.HOVERED: hover, ft.ControlState.DEFAULT: color},
        color=ft.Colors.WHITE,
        overlay_color=ft.Colors.with_opacity(0.10, ft.Colors.WHITE),
        shape=ft.RoundedRectangleBorder(radius=CARD_RADIUS),
    )


GREEN_BUTTON_STYLE = _filled_style(GREEN, GREEN_HOVER)
BLUE_BUTTON_STYLE = _filled_style(BLUE, BLUE_HOVER)
RED_BUTTON_STYLE = _filled_style(RED, RED_HOVER)

OUTLINED_GREEN_STYLE = ft.ButtonStyle(
    color=GREEN_LIGHT,
    side=ft.BorderSide(1, GREEN),
    overlay_color=ft.Colors.with_opacity(0.10, GREEN),
    shape=ft.RoundedRectangleBorder(radius=CARD_RADIUS),
)


def apply_page_theme(page: ft.Page) -> None:
    page.fonts = {
        MONO_FONT: "fonts/JetBrainsMono-SemiBold.ttf",
        TITLE_FONT: "fonts/SpaceGrotesk-SemiBold.ttf",
    }
    page.bgcolor = BACKGROUND
    page.dark_theme = ft.Theme(
        color_scheme=ft.ColorScheme(
            primary=BLUE,
            on_primary=ft.Colors.WHITE,
            primary_container="#13224A",
            on_primary_container="#DCE5FA",
            secondary=ACCENT,
            on_secondary=BACKGROUND,
            surface=PANEL,
            on_surface=TEXT,
            on_surface_variant=MUTED,
            surface_container_lowest=BACKGROUND,
            surface_container_low="#070707",
            surface_container=PANEL,
            surface_container_high=CARD_HOVER,
            surface_container_highest=CARD,
            outline=BORDER_STRONG,
            outline_variant=BORDER,
            error=RED_LIGHT,
        ),
        scaffold_bgcolor=BACKGROUND,
        divider_color=BORDER,
        slider_theme=ft.SliderTheme(
            active_track_color=BLUE,
            inactive_track_color=BORDER_STRONG,
            thumb_color=ft.Colors.WHITE,
            overlay_color=ft.Colors.with_opacity(0.15, BLUE),
        ),
        switch_theme=ft.SwitchTheme(
            thumb_color={ft.ControlState.SELECTED: ft.Colors.WHITE, ft.ControlState.DEFAULT: MUTED},
            track_color={ft.ControlState.SELECTED: BLUE, ft.ControlState.DEFAULT: CARD_HOVER},
            track_outline_color={ft.ControlState.SELECTED: BLUE, ft.ControlState.DEFAULT: BORDER_STRONG},
        ),
        tooltip_theme=ft.TooltipTheme(
            decoration=ft.BoxDecoration(
                bgcolor=CARD_HOVER,
                border=ft.Border.all(1, BORDER_STRONG),
                border_radius=6,
            ),
            text_style=ft.TextStyle(color=TEXT, size=12),
        ),
    )
    page.theme_mode = ft.ThemeMode.DARK


def title_text(value: str = "", *, size: int, **kwargs) -> ft.Text:
    """Panel / editor / section titles in Space Grotesk."""
    return ft.Text(value, size=size, font_family=TITLE_FONT, weight=ft.FontWeight.W_600, **kwargs)


def caption(value: str, **kwargs) -> ft.Text:
    """Small uppercase muted label above a group of controls or a readout."""
    return ft.Text(
        value.upper(),
        size=10,
        color=MUTED,
        weight=ft.FontWeight.W_600,
        style=ft.TextStyle(letter_spacing=1.2),
        **kwargs,
    )


def value_text(value: str, *, size: int = 13, color: str = TEXT, **kwargs) -> ft.Text:
    """A number or measurement in the monospace font."""
    return ft.Text(value, size=size, color=color, font_family=MONO_FONT, **kwargs)


def panel(content: ft.Control, *, padding=12, **kwargs) -> ft.Container:
    """A near-black surface with a thin border; the main building block of the layout."""
    return ft.Container(
        content=content,
        padding=padding,
        bgcolor=PANEL,
        border=ft.Border.all(1, BORDER),
        border_radius=PANEL_RADIUS,
        **kwargs,
    )


def card(content: ft.Control, *, padding=10, **kwargs) -> ft.Container:
    """A raised surface inside a panel."""
    return ft.Container(
        content=content,
        padding=padding,
        bgcolor=CARD,
        border=ft.Border.all(1, BORDER),
        border_radius=CARD_RADIUS,
        **kwargs,
    )


def green_button(text: str, **kwargs) -> ft.FilledButton:
    return ft.FilledButton(text, style=GREEN_BUTTON_STYLE, **kwargs)


def blue_button(text: str, **kwargs) -> ft.FilledButton:
    return ft.FilledButton(text, style=BLUE_BUTTON_STYLE, **kwargs)


def red_button(text: str, **kwargs) -> ft.FilledButton:
    return ft.FilledButton(text, style=RED_BUTTON_STYLE, **kwargs)
