"""Editors for the segments inside a motion."""

from math import degrees

import flet as ft

from model.motion import Curve, Hairpin, Line, apply_g1_forward, apply_g1_from_pose, clamp_field_coord, clamp_field_point
from theme import BLUE, BORDER, MUTED, OUTLINED_GREEN_STYLE, RED_LIGHT, caption, value_text
from ui.widgets import (
    LEFT_PANEL_WIDTH,
    TITLE_SIZE_SECTION,
    format_num,
    is_mounted,
    num_field,
    section_title,
    tag_line,
)


POINT_LABELS = ("P0", "P1", "P2", "P3")
HAIRPIN_FIELD_WIDTH = 92
HAIRPIN_WIDE_FIELD_WIDTH = 150


def build_segment_editor(motion_action, segment_index: int, previous_action) -> ft.Control:
    segment = motion_action.motion.segments[segment_index]
    if isinstance(segment, Hairpin):
        return build_hairpin_editor(motion_action, segment, segment_index, previous_action)
    return build_curve_editor(motion_action, segment, segment_index, previous_action)


def build_curve_editor(motion_action, curve: Curve, segment_index: int, previous_action) -> ft.Control:
    motion = motion_action.motion
    after_hairpin = motion.follows_hairpin(segment_index)
    point_fields: list[tuple[ft.TextField, ft.TextField]] = []

    def point_apply(index, axis):
        def set_value(v):
            v = clamp_field_coord(v)
            x, y = curve.points[index]
            curve.points[index] = (v, y) if axis == 0 else (x, v)
            if isinstance(curve, Line):
                curve.straighten()
            prev_pose = motion_action.previous_pose_for_segment(segment_index, previous_action)
            prev_motion = getattr(previous_action, "motion", None)
            if (
                segment_index == 0
                and prev_motion is not None
                and prev_motion.segments
                and isinstance(prev_motion.segments[-1], Hairpin)
            ):
                # The curve owns this pose; the hairpin in the previous motion follows it.
                prev_pose = None
                prev_motion.segments[-1].pin_to(curve.start_pose())
                prev_motion.segments[-1].exit_curvature = curve.start_curvature()
            motion_action.motion.enforce_g1_after_edit(segment_index, index, previous_pose=prev_pose)

        def on_apply(v):
            set_value(v)
            motion_action._notify_change(commit=False)

        def on_commit(v):
            set_value(v)
            motion_action._notify_change(commit=True)

        return on_apply, on_commit

    def max_speed_apply(v):
        curve.max_speed = v
        motion_action._notify_change(commit=False)

    def max_speed_commit(v):
        curve.max_speed = v
        motion_action._notify_change(commit=True)

    def reversed_change(e):
        curve.reversed = bool(e.control.value)
        if motion.g1_continuity or motion.snap_to_previous or motion.has_hairpin():
            prior = previous_action.end_pose() if previous_action is not None else None
            motion_action.motion.enforce_g1(previous_pose=prior)
        motion_action._notify_change(commit=True)

    point_rows = []
    labels = (("Start", 0), ("End", 3)) if isinstance(curve, Line) else tuple(
        (label, i) for i, label in enumerate(POINT_LABELS)
    )
    for label, i in labels:
        x, y = curve.points[i]
        px_apply, px_commit = point_apply(i, 0)
        py_apply, py_commit = point_apply(i, 1)
        fx = num_field("X", x, px_apply, on_commit=px_commit, width=72, clamp_field=True)
        fy = num_field("Y", y, py_apply, on_commit=py_commit, width=72, clamp_field=True)
        point_fields.append((fx, fy))
        point_rows.append(
            ft.Row(
                spacing=6,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
                controls=[
                    ft.Container(width=28, content=ft.Text(label, size=12, weight=ft.FontWeight.BOLD)),
                    fx,
                    fy,
                ],
            )
        )

    prev_pose = motion_action.previous_pose_for_segment(segment_index, previous_action)

    def snap_to_previous(e):
        if prev_pose is None:
            return
        if after_hairpin:
            motion.join_to_previous(segment_index)
        elif motion.g1_continuity and segment_index > 0:
            apply_g1_forward(motion_action.motion.segments[segment_index - 1], curve)
        elif motion.g1_continuity:
            apply_g1_from_pose(curve, prev_pose)
        else:
            px, py = clamp_field_point(prev_pose[0], prev_pose[1])
            curve.points[0] = (px, py)
        fx, fy = point_fields[0]
        fx.value = format_num(curve.points[0][0])
        fy.value = format_num(curve.points[0][1])
        if is_mounted(fx):
            fx.update()
            fy.update()
        motion_action._notify_change(commit=True)

    left_panel = ft.Column(
        spacing=10,
        controls=[
            num_field(
                "Max speed %",
                curve.max_speed,
                max_speed_apply,
                on_commit=max_speed_commit,
                width=LEFT_PANEL_WIDTH,
            ),
            ft.Row(
                spacing=8,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
                controls=[
                    ft.Text("Reversed", size=13),
                    ft.Switch(value=curve.reversed, on_change=reversed_change, disabled=after_hairpin),
                ],
            ),
            *(
                [ft.Text("Set by the hairpin before this curve.", size=11, color=ft.Colors.ON_SURFACE_VARIANT)]
                if after_hairpin
                else []
            ),
            ft.OutlinedButton(
                width=LEFT_PANEL_WIDTH,
                on_click=snap_to_previous,
                disabled=prev_pose is None,
                style=OUTLINED_GREEN_STYLE,
                content=ft.Row(
                    tight=True,
                    spacing=6,
                    controls=[
                        ft.Icon(ft.Icons.LINK, size=18),
                        ft.Text("Snap P0 to previous pose", size=13, no_wrap=True),
                    ],
                ),
            ),
            tag_line("Motion time", f"{motion_action.time:.0f} ms (continuous profile)", muted=True),
        ],
    )

    right_panel = ft.Column(
        spacing=8,
        controls=[
            section_title("Control points (in)", TITLE_SIZE_SECTION),
            *point_rows,
        ],
    )

    return ft.Row(
        vertical_alignment=ft.CrossAxisAlignment.START,
        controls=[
            ft.Container(width=LEFT_PANEL_WIDTH, content=left_panel),
            ft.Container(expand=True),
            ft.Container(alignment=ft.Alignment(1, -1), content=right_panel),
        ],
    )


def _percent(value: float) -> float:
    return min(max(value, 0.0), 100.0)


def build_hairpin_editor(motion_action, hairpin: Hairpin, segment_index: int, previous_action) -> ft.Control:
    limits = hairpin.limits()
    top_speed = limits.max_speed

    def changed(commit: bool):
        # Solving on every keystroke is too slow; the path updates when the edit is committed.
        if commit:
            motion_action._notify_change(commit=True)
        refresh_readouts()

    def edits(apply):
        def on_apply(v):
            apply(v)
            changed(False)

        def on_commit(v):
            apply(v)
            changed(True)

        return {"on_apply": on_apply, "on_commit": on_commit}

    def set_attr(name):
        return lambda v: setattr(hairpin, name, _percent(v))

    turn_readout = value_text("–")
    start_field = num_field("Start %", hairpin.start_speed, **edits(set_attr("start_speed")), width=HAIRPIN_FIELD_WIDTH)
    end_field = num_field("End %", hairpin.end_speed, **edits(set_attr("end_speed")), width=HAIRPIN_FIELD_WIDTH)
    max_field = num_field("Max %", hairpin.max_speed, **edits(set_attr("max_speed")), width=HAIRPIN_FIELD_WIDTH)
    angular_field = num_field(
        "Angular max %", hairpin.angular_max, **edits(set_attr("angular_max")), width=HAIRPIN_WIDE_FIELD_WIDTH
    )

    duration = value_text("–")
    peak_decel = value_text("–")
    sideways = value_text("–")
    along = value_text("–")
    reversal = value_text("–")
    exit_rate = value_text("–")
    warning = ft.Text("", size=11, color=RED_LIGHT, visible=False)
    limited_note = ft.Text("", size=11, color=MUTED, visible=False)
    unpinned_note = ft.Text(
        "No curve follows this hairpin, so the end is not pinned.",
        size=11,
        color=MUTED,
        visible=hairpin.pinned_end is None,
    )

    def refresh_readouts():
        plan = hairpin.plan if hairpin.plan is not None else hairpin.ensure_plan()
        entry = 100.0 * plan.entry_speed / top_speed
        exit_ = 100.0 * plan.exit_speed / top_speed
        turn_readout.value = f"{abs(degrees(hairpin.turn_rad)):.0f}°"
        unpinned_note.visible = hairpin.pinned_end is None
        duration.value = f"{plan.duration_s * 1000:.0f} ms"
        peak_decel.value = f"{plan.peak_decel:.0f} in/s²"
        sideways.value = f"{plan.lateral_extent:.1f} in"
        along.value = f"{plan.along_extent:.1f} in"
        reversal.value = "–" if plan.reversal_fraction is None else f"{100.0 * plan.reversal_fraction:.0f}% of turn"
        exit_rate.value = f"{plan.samples[-1]['av']:+.2f} rad/s" if plan.samples else "–"
        for field in (start_field, end_field):
            field.read_only = hairpin.optimal
        if hairpin.optimal:
            start_field.value = f"{entry:.1f}"
            end_field.value = f"{exit_:.1f}"
        warning.visible = not plan.within_limits
        warning.value = (
            "These speeds can't be reached within the drive limits, so the hairpin starts and ends at rest. "
            "Lower the start or end speed."
        )
        requested_entry, requested_exit = hairpin.profile_requested or (plan.entry_speed, plan.exit_speed)
        slower = []
        if plan.entry_speed < requested_entry - 0.005 * top_speed:
            slower.append(f"enters at {entry:.0f}%")
        if plan.exit_speed < requested_exit - 0.005 * top_speed:
            slower.append(f"leaves at {exit_:.0f}%")
        limited_note.visible = bool(slower)
        limited_note.value = "Neighbouring segments limit it: " + " and ".join(slower) + "." if slower else ""
        for control in (
            turn_readout, duration, peak_decel, sideways, along, reversal, exit_rate,
            warning, limited_note, unpinned_note, start_field, end_field,
        ):
            if is_mounted(control):
                control.update()

    def optimal_change(e):
        hairpin.optimal = bool(e.control.value)
        if not hairpin.optimal:
            plan = hairpin.ensure_plan()
            hairpin.start_speed = round(100.0 * plan.entry_speed / top_speed, 1)
            hairpin.end_speed = round(100.0 * plan.exit_speed / top_speed, 1)
        changed(True)

    def direction_chip(direction: str, label: str, icon) -> ft.Container:
        selected = hairpin.direction == direction

        def choose(e):
            if hairpin.direction != direction:
                hairpin.direction = direction
                hairpin.direction_manual = True
                changed(True)

        return ft.Container(
            expand=True,
            padding=ft.Padding.symmetric(vertical=6),
            border_radius=999,
            bgcolor=BLUE if selected else None,
            on_click=choose,
            content=ft.Row(
                spacing=4,
                tight=True,
                alignment=ft.MainAxisAlignment.CENTER,
                controls=[
                    ft.Icon(icon, size=15, color=ft.Colors.WHITE if selected else MUTED),
                    ft.Text(label, size=12, color=ft.Colors.WHITE if selected else MUTED),
                ],
            ),
        )

    direction_bar = ft.Container(
        width=LEFT_PANEL_WIDTH,
        padding=3,
        border_radius=999,
        border=ft.Border.all(1, BORDER),
        content=ft.Row(
            spacing=2,
            controls=[
                direction_chip("left", "Left", ft.Icons.U_TURN_LEFT),
                direction_chip("right", "Right", ft.Icons.U_TURN_RIGHT),
            ],
        ),
    )

    def readout(label: str, value: ft.Text) -> ft.Column:
        return ft.Column(spacing=2, tight=True, controls=[caption(label), value])

    refresh_readouts()
    left_panel = ft.Column(
        spacing=10,
        controls=[
            ft.Row(
                spacing=8,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
                controls=[
                    ft.Text("Optimal", size=13),
                    ft.Switch(value=hairpin.optimal, on_change=optimal_change),
                ],
            ),
            ft.Text(
                "Entry and exit speeds that minimise the hairpin's time plus what the neighbouring curves "
                "lose braking for it and relaunching after it."
                if hairpin.optimal
                else "Speeds are percentages of the robot's max speed; start and end stay at or below max.",
                size=11,
                color=MUTED,
            ),
            direction_bar,
            ft.Row(spacing=8, controls=[max_field]),
            readout("Turn", turn_readout),
            ft.Row(spacing=8, controls=[start_field, end_field]),
            warning,
            limited_note,
            unpinned_note,
        ],
    )
    right_panel = ft.Column(
        spacing=10,
        controls=[
            section_title("Turning", TITLE_SIZE_SECTION),
            angular_field,
            ft.Text(
                "The turn comes from the curves on either side. Drag those curves' handles to move "
                "the hairpin; the path is solved when the drag ends.",
                size=11,
                color=MUTED,
                width=HAIRPIN_WIDE_FIELD_WIDTH,
            ),
            ft.Row(spacing=18, controls=[readout("Duration", duration), readout("Peak decel", peak_decel)]),
            ft.Row(spacing=18, controls=[readout("Reverses at", reversal), readout("Exit turn", exit_rate)]),
            ft.Row(spacing=18, controls=[readout("Sideways", sideways), readout("Along", along)]),
        ],
    )
    return ft.Row(
        vertical_alignment=ft.CrossAxisAlignment.START,
        controls=[
            ft.Container(width=LEFT_PANEL_WIDTH, content=left_panel),
            ft.Container(expand=True),
            ft.Container(alignment=ft.Alignment(1, -1), content=right_panel),
        ],
    )
