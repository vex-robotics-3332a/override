import bootstrap  # noqa: F401  (must run before the Profiler-level imports below)

import flet as ft

import keys
from settings import field_image_for_background, get_field_background
from theme import apply_page_theme
from ui.action_items import CanvasAnchor, CanvasSegment, OptimizedMotionAction, RobotAction
from ui.charts import VelocityCharts
from ui.field import FieldCanvas
from ui.modes import MODE_VISUALIZE
from ui.sidebar import Sidebar


def main(page: ft.Page):
    page.title = "Path Planner"
    page.padding = 0
    apply_page_theme(page)

    def refresh_scene():
        action_list = sidebar.action_list
        start = action_list.start_action()
        segments = []
        optimized = []
        for motion_action in action_list.motion_actions():
            if isinstance(motion_action, OptimizedMotionAction):
                selected = action_list.selected is motion_action or (
                    action_list._selected_anchor is not None
                    and action_list._selected_anchor[0] is motion_action
                )
                optimized.append((motion_action, selected or motion_action in action_list._multi))
                continue
            for i, _ in enumerate(motion_action.motion.segments):
                canvas_segment = CanvasSegment(motion_action, i)
                canvas_segment.emphasis = action_list.segment_emphasis(motion_action, i)
                segments.append((canvas_segment, action_list.segment_selected(motion_action, i)))
        field.set_scene(
            start.end_pose(),
            segments,
            start_action=start,
            start_selected=(action_list.selected is start),
            robot_specs=sidebar.robot_specs,
            robot_image=sidebar.robot_image,
            body_opacity=sidebar.body_opacity,
            optimized=optimized,
        )
        action_list.emit_charts()

    def on_playback_pose(pose):
        field.set_playback_pose(pose)

    def on_visualize_frame(frame):
        if frame is None:
            field.clear_visualize()
            return
        field.set_visualize(
            path=frame.get("path") or [],
            desired=frame.get("desired"),
            actual=frame.get("actual"),
            active=True,
        )

    def on_capture_overlay(frame):
        if frame is None:
            field.clear_capture_overlay()
            return
        field.set_capture_overlay(
            path=frame.get("path") or [],
            actual=frame.get("actual"),
            active=True,
        )

    def on_pose_visibility(desired: bool, actual: bool):
        field.set_pose_visibility(desired=desired, actual=actual)

    def on_field_background_change(key: str):
        field.set_field_image(field_image_for_background(key))

    def on_canvas_action_select(target: RobotAction | CanvasSegment):
        if sidebar.mode == MODE_VISUALIZE:
            return
        action_list = sidebar.action_list
        action_list.focus_keys()
        if isinstance(target, CanvasSegment):
            action_list.select_segment(target.motion_action, target.segment_index)
        elif isinstance(target, CanvasAnchor):
            action_list.select_anchor(target.action, target.index)
        elif isinstance(target, OptimizedMotionAction):
            action_list.select(target)
        else:
            action_list.select(target)

    def on_canvas_point_drag(target, point_index, x, y):
        if sidebar.mode == MODE_VISUALIZE:
            return
        if isinstance(target, CanvasAnchor):
            target.action.path.set_anchor_xy(target.index, x, y)
            target.action.recompute_profile()
            return
        sidebar.action_list.apply_live_g1(target, point_index)

    def on_canvas_point_drag_end(target):
        if sidebar.mode == MODE_VISUALIZE:
            return
        sidebar.action_list.on_canvas_point_drag_end(target)

    def on_keyboard(e: ft.KeyboardEvent):
        # Page events carry live modifier flags; use them to unstick missed key-ups.
        keys.sync_modifiers(shift=e.shift, ctrl=e.ctrl, alt=e.alt, meta=e.meta)
        if sidebar.handle_keyboard(e):
            return
        if not (e.ctrl or e.meta):
            return
        key = (e.key or "").upper()
        action_list = sidebar.action_list
        if key == "S":
            sidebar.save_selected_routine()
        elif key == "Z" and e.shift:
            action_list.redo()
        elif key == "Z":
            action_list.undo()
        elif key == "Y":
            action_list.redo()

    def on_window_event(e: ft.WindowEvent):
        # Blur/minimize often swallows the Shift key-up from the KeyboardListener.
        if e.type in (
            ft.WindowEventType.BLUR,
            ft.WindowEventType.MINIMIZE,
            ft.WindowEventType.FOCUS,
        ):
            keys.clear()

    field = FieldCanvas(
        field_image_for_background(get_field_background()),
        on_click=lambda x, y: sidebar.action_list.on_field_click(x, y),
        on_motion_select=on_canvas_action_select,
        on_point_drag=on_canvas_point_drag,
        on_point_drag_end=on_canvas_point_drag_end,
    )

    charts = VelocityCharts()
    field.on_width_change = charts.set_width

    sidebar = Sidebar(page, on_scene_change=refresh_scene)
    sidebar.on_playback_pose = on_playback_pose
    sidebar.on_charts = charts.show
    sidebar.on_visualize_frame = on_visualize_frame
    sidebar.on_capture_overlay = on_capture_overlay
    sidebar.on_pose_visibility = on_pose_visibility
    sidebar.on_field_background_change = on_field_background_change
    field.set_pose_visibility(
        desired=sidebar.show_desired, actual=sidebar.show_actual
    )

    page.on_keyboard_event = on_keyboard
    page.window.on_event = on_window_event
    if page.web:
        # Otherwise the browser's menu covers the action list's right-click menu.
        page.run_task(ft.BrowserContextMenu().disable)
    page.add(
        # The listener sees every key from focused descendants, so held
        # modifiers (for shift-click) are known wherever focus is. It ignores
        # `expand`, hence the Container.
        ft.Container(
            expand=True,
            content=ft.KeyboardListener(
                autofocus=True,
                on_key_down=lambda e: keys.key_down(e.key),
                on_key_up=lambda e: keys.key_up(e.key),
                content=ft.Row(
                    expand=True,
                    spacing=0,
                    vertical_alignment=ft.CrossAxisAlignment.STRETCH,
                    controls=[
                        ft.Column(
                            spacing=0,
                            controls=[
                                ft.Container(expand=True, content=field.control),
                                charts.control,
                            ],
                        ),
                        sidebar.control,
                    ],
                ),
            ),
        )
    )

    refresh_scene()


ft.run(main, assets_dir="assets")
