mod geom;
mod library;
mod mcl;
mod playback;
mod sensors;
mod settings_file;
mod settings_ui;
mod tuning;

use std::collections::VecDeque;
use std::time::Instant;

use geom::{
    Angle, CartesianVector, Pose, FIELD_HEIGHT, FIELD_IMAGE_INCHES, FIELD_WALL_INCHES, FIELD_WIDTH,
};
use macroquad::prelude::*;
use mcl::{Lidar, MCL};
use playback::PlaybackSession;
use sensors::{robot_sensors, FieldRect};
use settings_ui::SettingsForm;
use tuning::FieldArt;

const PARTICLES: usize = 500;
const TICK_HZ: f64 = 100.0;
/// VEX distance sensors sample at about every 33 ms (30.30303hz why). Odometry stays at 100 Hz.
const SENSOR_PERIOD: f64 = 0.033;
const TOP_BAR: f32 = 64.0;
const SIDEBAR_W: f32 = 312.0;
const PLAYBACK_BAR: f32 = 72.0;
const SPEEDS: [f64; 5] = [0.25, 0.5, 1.0, 2.0, 4.0];
const GRAPH_HEIGHT: f32 = 176.0;
const MARGIN: f32 = 16.0;
const ERROR_WINDOW_SECS: f64 = 60.0;

struct Robot {
    pose: Pose,
}

struct View {
    origin_x: f32,
    origin_y: f32,
    scale: f32,
}

impl View {
    fn fit(area: ScreenRect) -> Self {
        let avail_w = (area.w - MARGIN * 2.0).max(1.0);
        let avail_h = (area.h - MARGIN * 2.0).max(1.0);
        let scale = (avail_w / FIELD_IMAGE_INCHES as f32).min(avail_h / FIELD_IMAGE_INCHES as f32);
        let image_px = FIELD_IMAGE_INCHES as f32 * scale;
        let extra_x = (avail_w - image_px).max(0.0);
        let extra_y = (avail_h - image_px).max(0.0);
        let image_left = area.x + MARGIN + extra_x * 0.5;
        let image_top = area.y + MARGIN + extra_y * 0.5;
        let wall = FIELD_WALL_INCHES as f32 * scale;
        Self {
            origin_x: image_left + wall,
            origin_y: image_top + image_px - wall,
            scale,
        }
    }

    fn map(&self, x: f64, y: f64) -> Vec2 {
        vec2(
            self.origin_x + x as f32 * self.scale,
            self.origin_y - y as f32 * self.scale,
        )
    }

    fn unmap(&self, screen_x: f32, screen_y: f32) -> (f64, f64) {
        (
            ((screen_x - self.origin_x) / self.scale) as f64,
            ((self.origin_y - screen_y) / self.scale) as f64,
        )
    }
}

fn window_conf() -> Conf {
    Conf {
        window_title: "MCL Field Simulator".to_owned(),
        window_width: 1280,
        window_height: 1220,
        high_dpi: true,
        ..Default::default()
    }
}

async fn load_field_image(file: &str) -> Option<Texture2D> {
    let path = format!(
        "{}/../Profiler/path_planner/assets/{file}",
        env!("CARGO_MANIFEST_DIR")
    );
    match load_texture(&path).await {
        Ok(texture) => {
            texture.set_filter(FilterMode::Linear);
            Some(texture)
        }
        Err(err) => {
            eprintln!("field image {path}: {err}");
            None
        }
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let (mut settings_store, persisted) = settings_file::SettingsStore::load();
    let mut tuning = persisted.tuning;
    let mut image_path = persisted.image_path;
    let mut settings_form = SettingsForm::new(&tuning, &image_path);
    let (mut robot_picture, mut robot_aspect) =
        load_robot_picture(&image_path).unwrap_or((None, 1.0));
    let match_field = load_field_image("override_match.png").await;
    let skills_field = load_field_image("override_skills.png").await;
    let mut robot = Robot {
        pose: persisted.start,
    };
    let mut saved_start = persisted.start;
    let mut filter = MCL::<PARTICLES>::new(Lidar::new(robot_sensors()), tuning.xy_noise);
    filter.scatter_uniform(robot.pose.heading);

    let mut tick_accum = 0.0;
    let tick_period = 1.0 / TICK_HZ;
    let mut sensor_accum = SENSOR_PERIOD;
    let mut obstacles: Vec<FieldRect> = Vec::new();
    let mut drag_start: Option<(f64, f64)> = None;
    let mut kidnap: Option<(f64, f64)> = None;
    let mut trace = ErrorTrace::new();
    let mut pose_form = PoseFormState::from_pose(robot.pose);
    pose_form.kidnap = persisted.kidnap;
    let mut snap_belief = false;
    let mut pose_set = false;
    let mut mode = AppMode::Sim;
    let mut playback: Option<PlaybackSession<PARTICLES>> = None;
    let mut playback_error = String::new();
    let mut playing = false;
    let mut speed_index = 2usize;
    let mut accrued_ms = 0.0;
    let mut scrubbing = false;
    let mut beam_draw = BeamDraw::Odometry;
    let mut library = LibraryUi::new();
    let mut origin = PlaybackOrigin::Sd;

    loop {
        let dt = (get_frame_time() as f64).min(0.1);
        let shell = shell_layout(mode);
        let view = View::fit(shell.field);
        let side = side_layout(
            &shell.side,
            mode == AppMode::Playback,
            matches!(origin, PlaybackOrigin::Sd),
            &library.saves,
            &library.query,
            library.menu_open,
        );
        let graph = graph_layout();
        let fields = side.fields;
        let tabs = tab_layout();
        let transport = transport_layout(&shell.transport);
        let (mouse_x, mouse_y) = mouse_position();

        if mode == AppMode::Settings && (settings_form.focus.is_some() || settings_form.path_focus)
        {
            settings_form.type_keys(&mut tuning);
        } else if mode == AppMode::Playback && library.name_focus && pose_form.focus.is_none() {
            if library.type_name() {
                if matches!(origin, PlaybackOrigin::Sd) {
                    save_named_playback(
                        &mut library,
                        playback.as_ref(),
                        &pose_form,
                        saved_start,
                        &mut playback_error,
                    );
                } else {
                    rename_shown(&mut library, &origin);
                }
            }
        } else if mode == AppMode::Playback && library.search_focus && pose_form.focus.is_none() {
            if library.type_search() {
                let picked = library
                    .saves
                    .iter()
                    .find(|saved| name_matches(&saved.name, &library.query))
                    .map(|saved| (saved.id.clone(), saved.name.clone()));
                if let Some((id, name)) = picked {
                    if open_saved(
                        &id,
                        &mut playback,
                        &mut pose_form,
                        &mut robot,
                        &mut saved_start,
                        tuning.xy_noise,
                        &mut playback_error,
                        &mut accrued_ms,
                        &mut playing,
                        &mut trace,
                    ) {
                        origin = PlaybackOrigin::Saved(id);
                        library.name = name;
                    }
                }
                library.menu_open = false;
                library.search_focus = false;
            }
        } else if pose_form.focus.is_some() {
            pose_form.type_keys();
            if mode != AppMode::Playback
                && (is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter))
            {
                apply_pose_form(
                    &mut pose_form,
                    &mut robot,
                    mode,
                    &mut playback,
                    &mut snap_belief,
                    &mut pose_set,
                    &mut kidnap,
                    &mut accrued_ms,
                    &mut playing,
                    &mut trace,
                );
            }
        } else {
            if mode == AppMode::Sim
                && (is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete))
            {
                obstacles.pop();
            }
            while get_char_pressed().is_some() {}
        }
        if mode == AppMode::Sim
            && is_key_pressed(KeyCode::R)
            && pose_form.focus.is_none()
            && !library.name_focus
            && !library.search_focus
        {
            filter.scatter_uniform(robot.pose.heading);
        }

        let cursor = view.unmap(mouse_x, mouse_y);
        if is_mouse_button_pressed(MouseButton::Left) {
            if tabs.sim.contains(mouse_x, mouse_y) {
                settings_form.commit(&mut tuning);
                settings_form.focus = None;
                mode = AppMode::Sim;
                playing = false;
            } else if tabs.playback.contains(mouse_x, mouse_y) {
                settings_form.commit(&mut tuning);
                settings_form.focus = None;
                mode = AppMode::Playback;
                playing = false;
                if playback.is_none() {
                    match playback::load_default() {
                        Ok(log) => {
                            playback = Some(PlaybackSession::start(
                                log,
                                form_pose(&pose_form, robot.pose),
                                tuning.xy_noise,
                            ));
                            playback_error.clear();
                            accrued_ms = 0.0;
                            trace.clear();
                            origin = PlaybackOrigin::Sd;
                        }
                        Err(err) => playback_error = err,
                    }
                }
            } else if tabs.settings.contains(mouse_x, mouse_y) {
                settings_form.commit(&mut tuning);
                mode = AppMode::Settings;
                playing = false;
                pose_form.focus = None;
            } else if mode == AppMode::Settings {
                let settings_layout = settings_ui::layout(settings_form.scroll, TOP_BAR + 8.0);
                settings_form.handle_press(&mut tuning, mouse_x, mouse_y, &settings_layout);
            } else if mode == AppMode::Playback {
                if let Some(id) = side.hit_delete(mouse_x, mouse_y) {
                    library.note = match library::delete(&id) {
                        Ok(()) => {
                            if matches!(&origin, PlaybackOrigin::Saved(shown) if shown == &id) {
                                origin = PlaybackOrigin::Sd;
                                library.name.clear();
                            }
                            "deleted".to_string()
                        }
                        Err(err) => err,
                    };
                    library.note_until = 0.0;
                    library.saves = library::list();
                } else if let Some(id) = side.hit_open(mouse_x, mouse_y) {
                    if id == SD_ROW {
                        origin = PlaybackOrigin::Sd;
                        library.name.clear();
                        library.note.clear();
                        library.note_until = 0.0;
                        reload_shown(
                            &origin,
                            &mut playback,
                            &mut pose_form,
                            &mut robot,
                            &mut saved_start,
                            tuning.xy_noise,
                            &mut playback_error,
                            &mut accrued_ms,
                            &mut playing,
                            &mut trace,
                        );
                        library.name_focus = false;
                        library.search_focus = false;
                        library.menu_open = false;
                    } else {
                        let name = library
                            .saves
                            .iter()
                            .find(|saved| saved.id == id)
                            .map(|saved| saved.name.clone());
                        if open_saved(
                            &id,
                            &mut playback,
                            &mut pose_form,
                            &mut robot,
                            &mut saved_start,
                            tuning.xy_noise,
                            &mut playback_error,
                            &mut accrued_ms,
                            &mut playing,
                            &mut trace,
                        ) {
                            origin = PlaybackOrigin::Saved(id);
                            if let Some(name) = name {
                                library.name = name;
                            }
                        }
                        library.name_focus = false;
                        library.search_focus = false;
                        library.menu_open = false;
                    }
                } else if side.odom.contains(mouse_x, mouse_y) {
                    tuning.show_odom = !tuning.show_odom;
                } else if side.mcl.contains(mouse_x, mouse_y) {
                    tuning.show_mcl = !tuning.show_mcl;
                } else if side.reload.w > 0.0 && side.reload.contains(mouse_x, mouse_y) {
                    reload_shown(
                        &origin,
                        &mut playback,
                        &mut pose_form,
                        &mut robot,
                        &mut saved_start,
                        tuning.xy_noise,
                        &mut playback_error,
                        &mut accrued_ms,
                        &mut playing,
                        &mut trace,
                    );
                } else if side.name.w > 0.0 && side.name.contains(mouse_x, mouse_y) {
                    library.name_focus = true;
                    library.search_focus = false;
                    library.menu_open = false;
                    pose_form.focus = None;
                } else if side.save.w > 0.0 && side.save.contains(mouse_x, mouse_y) {
                    save_named_playback(
                        &mut library,
                        playback.as_ref(),
                        &pose_form,
                        saved_start,
                        &mut playback_error,
                    );
                } else if side.rename.w > 0.0 && side.rename.contains(mouse_x, mouse_y) {
                    rename_shown(&mut library, &origin);
                } else if side.search.contains(mouse_x, mouse_y) {
                    library.search_focus = true;
                    library.name_focus = false;
                    library.menu_open = true;
                    pose_form.focus = None;
                    library.saves = library::list();
                } else if let Some(index) = side
                    .beams
                    .iter()
                    .position(|rect| rect.contains(mouse_x, mouse_y))
                {
                    beam_draw = BeamDraw::ALL[index];
                } else if transport.play.contains(mouse_x, mouse_y) {
                    if let Some(session) = playback.as_mut() {
                        if playing {
                            playing = false;
                        } else {
                            if session.finished() {
                                session.seek(0.0);
                                accrued_ms = 0.0;
                            }
                            playing = true;
                        }
                    }
                } else if let Some(index) = transport
                    .speeds
                    .iter()
                    .position(|rect| rect.contains(mouse_x, mouse_y))
                {
                    speed_index = index;
                } else if transport.slider.contains(mouse_x, mouse_y) {
                    playing = false;
                    scrubbing = true;
                    if let Some(session) = playback.as_mut() {
                        session.seek(slider_time(
                            &transport.slider,
                            mouse_x,
                            session.duration_ms(),
                        ));
                        accrued_ms = 0.0;
                    }
                } else if focus_pose_field(&mut pose_form, &fields, mouse_x, mouse_y) {
                    library.name_focus = false;
                    library.search_focus = false;
                    library.menu_open = false;
                } else if fields.set.w > 0.0 && fields.set.contains(mouse_x, mouse_y) {
                    apply_pose_form(
                        &mut pose_form,
                        &mut robot,
                        mode,
                        &mut playback,
                        &mut snap_belief,
                        &mut pose_set,
                        &mut kidnap,
                        &mut accrued_ms,
                        &mut playing,
                        &mut trace,
                    );
                } else if fields.kidnap.w > 0.0 && fields.kidnap.contains(mouse_x, mouse_y) {
                    pose_form.kidnap = !pose_form.kidnap;
                } else if graph.clear.contains(mouse_x, mouse_y) {
                    trace.clear();
                    if let Some(session) = playback.as_mut() {
                        session.route.clear();
                    }
                } else if graph.button.contains(mouse_x, mouse_y) {
                    match playback.as_ref() {
                        Some(session) => trace.export_rows(&session.route),
                        None => trace.export(),
                    }
                } else {
                    pose_form.focus = None;
                    library.name_focus = false;
                    library.search_focus = false;
                    library.menu_open = false;
                }
            } else if side.odom.contains(mouse_x, mouse_y) {
                tuning.show_odom = !tuning.show_odom;
            } else if side.mcl.contains(mouse_x, mouse_y) {
                tuning.show_mcl = !tuning.show_mcl;
            } else if focus_pose_field(&mut pose_form, &fields, mouse_x, mouse_y) {
            } else if fields.set.contains(mouse_x, mouse_y) {
                apply_pose_form(
                    &mut pose_form,
                    &mut robot,
                    mode,
                    &mut playback,
                    &mut snap_belief,
                    &mut pose_set,
                    &mut kidnap,
                    &mut accrued_ms,
                    &mut playing,
                    &mut trace,
                );
            } else if fields.kidnap.contains(mouse_x, mouse_y) {
                pose_form.kidnap = !pose_form.kidnap;
            } else if graph.clear.contains(mouse_x, mouse_y) {
                trace.clear();
            } else if graph.button.contains(mouse_x, mouse_y) {
                trace.export();
            } else if shell.field.contains(mouse_x, mouse_y)
                && robot_contains(robot.pose, cursor, &tuning)
            {
                pose_form.focus = None;
                kidnap = Some((cursor.0 - robot.pose.x, cursor.1 - robot.pose.y));
                drag_start = None;
            } else if shell.field.contains(mouse_x, mouse_y) && on_field(cursor) {
                pose_form.focus = None;
                drag_start = Some(clamp_to_field(cursor));
            } else {
                pose_form.focus = None;
            }
        }
        if scrubbing {
            if is_mouse_button_down(MouseButton::Left) {
                if let Some(session) = playback.as_mut() {
                    session.seek(slider_time(
                        &transport.slider,
                        mouse_x,
                        session.duration_ms(),
                    ));
                    accrued_ms = 0.0;
                }
            } else {
                scrubbing = false;
            }
        }
        if mode == AppMode::Settings {
            let wheel = mouse_wheel().1;
            if wheel != 0.0 && !settings_form.dragging_opacity {
                settings_form.scroll = (settings_form.scroll - wheel * 36.0).max(0.0);
            }
        }
        let settings_top = TOP_BAR + 8.0;
        let settings_layout = settings_ui::layout(settings_form.scroll, settings_top);
        settings_form.scroll = settings_form.scroll.min(settings_layout.max_scroll);
        if settings_form.dragging_opacity {
            if is_mouse_button_down(MouseButton::Left) {
                settings_form.drag_opacity(&mut tuning, mouse_x, &settings_layout);
            } else {
                settings_form.dragging_opacity = false;
            }
        }

        tuning.apply_filter(&mut filter);
        if let Some(session) = playback.as_mut() {
            tuning.apply_playback(session);
        }
        let field_image = match tuning.field {
            FieldArt::Match => match_field.as_ref(),
            FieldArt::Skills => skills_field.as_ref(),
        };
        if !settings_form.path_focus && settings_form.path_text != image_path {
            image_path = settings_form.path_text.clone();
            match load_robot_picture(&image_path) {
                Ok((picture, aspect)) => {
                    robot_picture = picture;
                    robot_aspect = aspect;
                }
                Err(err) => {
                    robot_picture = None;
                    settings_form.error = err;
                }
            }
        }
        let scene = Scene {
            tuning: &tuning,
            picture: robot_picture.as_ref(),
            aspect: robot_aspect,
        };

        let drag_cursor = clamp_to_field(cursor);
        let drag_rect = drag_start.map(|start| FieldRect::from_corners(start, drag_cursor));
        let release_drag = is_mouse_button_released(MouseButton::Left);

        if mode == AppMode::Sim {
            let typing = pose_form.focus.is_some() || library.name_focus || library.search_focus;
            let forward = if typing {
                0.0
            } else {
                drive_axis(KeyCode::W, KeyCode::Up, KeyCode::S, KeyCode::Down)
            };
            let turn = if typing {
                0.0
            } else {
                drive_axis(KeyCode::A, KeyCode::Left, KeyCode::D, KeyCode::Right)
            };
            tick_accum += dt;
            filter.lidar.obstacles = obstacles.clone();

            let inset = chassis_inset(&tuning);
            if let Some(grab) = kidnap {
                robot.pose.x = (cursor.0 - grab.0).clamp(inset, FIELD_WIDTH - inset);
                robot.pose.y = (cursor.1 - grab.1).clamp(inset, FIELD_HEIGHT - inset);
            }

            while tick_accum >= tick_period {
                let applied = if kidnap.is_some() || pose_set {
                    CartesianVector::new(0.0, 0.0)
                } else {
                    integrate_motion(
                        &mut robot,
                        forward,
                        turn,
                        tick_period,
                        tuning.linear_speed,
                        tuning.turn_speed_deg,
                        inset,
                    )
                };
                filter.set_true_pose(robot.pose);
                filter.lidar.hold_readings =
                    !sensor_due(&mut sensor_accum, tick_period, tuning.sensor_period_s());
                filter.tick(
                    Pose::new(applied.x, applied.y, Angle::ZERO),
                    robot.pose.heading,
                );
                tick_accum -= tick_period;
            }

            if release_drag {
                if kidnap.take().is_none() {
                    if let Some(rect) = drag_rect {
                        if rect.width() >= 0.5 && rect.height() >= 0.5 {
                            obstacles.push(rect);
                        }
                    }
                }
                drag_start = None;
            }

            filter.lidar.obstacles = obstacles.clone();
            filter.set_true_pose(robot.pose);
            filter.average_pose.heading = robot.pose.heading;
            if snap_belief {
                filter.place_belief(robot.pose);
                snap_belief = false;
            }
            pose_set = false;
            trace.push(pose_error(&robot, &filter));

            let detail = format!(
                "Sensors {}/4    WASD drives    R resets",
                filter.lidar.hit_count()
            );
            draw_frame(
                &robot,
                &filter,
                &view,
                &obstacles,
                if drag_start.is_some() {
                    drag_rect
                } else {
                    None
                },
                kidnap.is_some(),
                &trace,
                &graph,
                BeamDraw::Odometry,
                field_image,
                tuning.field_opacity,
                None,
                &scene,
            );
            draw_sidebar(
                &shell.side,
                &side,
                &robot,
                &filter,
                &pose_form,
                &detail,
                "Field drag: obstacle. Robot drag: kidnap.",
                false,
                tuning.show_odom,
                tuning.show_mcl,
                BeamDraw::Odometry,
                &library,
                &origin,
                false,
            );
        } else if mode == AppMode::Playback {
            if let Some(session) = playback.as_mut() {
                if playing && !scrubbing {
                    accrued_ms += dt * 1000.0 * SPEEDS[speed_index];
                    let mut steps = 0;
                    while steps < 500 {
                        if session.finished() {
                            playing = false;
                            break;
                        }
                        let wait = session.wait_ms();
                        if wait > 0.0 && accrued_ms < wait {
                            break;
                        }
                        if wait > 0.0 {
                            accrued_ms -= wait;
                        }
                        session.step();
                        steps += 1;
                    }
                }
                let shown = Robot { pose: session.pose };
                let detail = format!(
                    "Sensors {}/4   {:5.2} / {:5.2} s",
                    session.filter.lidar.hit_count(),
                    session.clock_ms / 1000.0,
                    session.duration_ms() / 1000.0,
                );
                draw_frame(
                    &shown,
                    &session.filter,
                    &view,
                    &[],
                    None,
                    false,
                    &trace,
                    &graph,
                    beam_draw,
                    field_image,
                    tuning.field_opacity,
                    Some((session.route.as_slice(), session.clock_ms / 1000.0)),
                    &scene,
                );
                draw_transport(
                    &shell.transport,
                    &transport,
                    playing,
                    speed_index,
                    session.clock_ms,
                    session.duration_ms(),
                    &detail,
                );
                draw_sidebar(
                    &shell.side,
                    &side,
                    &shown,
                    &session.filter,
                    &pose_form,
                    "",
                    &playback_error,
                    true,
                    tuning.show_odom,
                    tuning.show_mcl,
                    beam_draw,
                    &library,
                    &origin,
                    true,
                );
            } else {
                draw_frame(
                    &robot,
                    &filter,
                    &view,
                    &[],
                    None,
                    false,
                    &trace,
                    &graph,
                    beam_draw,
                    field_image,
                    tuning.field_opacity,
                    None,
                    &scene,
                );
                draw_transport(
                    &shell.transport,
                    &transport,
                    false,
                    speed_index,
                    0.0,
                    0.0,
                    "",
                );
                draw_sidebar(
                    &shell.side,
                    &side,
                    &robot,
                    &filter,
                    &pose_form,
                    "",
                    &playback_error,
                    true,
                    tuning.show_odom,
                    tuning.show_mcl,
                    beam_draw,
                    &library,
                    &origin,
                    true,
                );
            }
        } else {
            clear_background(Color::from_rgba(18, 20, 24, 255));
            settings_ui::draw(
                &settings_form,
                &tuning,
                &settings_layout,
                settings_top,
                field_image.is_some(),
            );
        }
        draw_tabs(&tabs, mode);
        if let Some(pose) = committed_start(&pose_form) {
            saved_start = pose;
        }
        settings_store.store(&tuning, saved_start, pose_form.kidnap, &image_path);
        next_frame().await;
    }
}

struct Scene<'a> {
    tuning: &'a tuning::Tuning,
    picture: Option<&'a Texture2D>,
    aspect: f32,
}

#[derive(Clone)]
enum PlaybackOrigin {
    Sd,
    Saved(String),
}

struct LibraryUi {
    name: String,
    name_focus: bool,
    query: String,
    search_focus: bool,
    menu_open: bool,
    saves: Vec<library::SavedPlayback>,
    note: String,
    /// `get_time` when a temporary note should give way to the “showing …” line. `0` keeps the note.
    note_until: f64,
}

impl LibraryUi {
    fn new() -> Self {
        Self {
            name: String::new(),
            name_focus: false,
            query: String::new(),
            search_focus: false,
            menu_open: false,
            saves: library::list(),
            note: String::new(),
            note_until: 0.0,
        }
    }

    fn type_name(&mut self) -> bool {
        if is_key_pressed(KeyCode::Escape) {
            self.name_focus = false;
            return false;
        }
        if is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter) {
            self.name_focus = false;
            return true;
        }
        if is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete) {
            self.name.pop();
        }
        while let Some(ch) = get_char_pressed() {
            if (ch.is_ascii_alphanumeric() || ch == ' ' || ch == '-' || ch == '_')
                && self.name.len() < 40
            {
                self.name.push(ch);
            }
        }
        false
    }

    fn type_search(&mut self) -> bool {
        if is_key_pressed(KeyCode::Escape) {
            self.search_focus = false;
            self.menu_open = false;
            return false;
        }
        if is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter) {
            return true;
        }
        if is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete) {
            self.query.pop();
        }
        while let Some(ch) = get_char_pressed() {
            if !ch.is_control() && self.query.len() < 40 {
                self.query.push(ch);
            }
        }
        false
    }
}

struct SaveRow {
    id: String,
    open: ScreenRect,
    delete: ScreenRect,
}

struct Shell {
    field: ScreenRect,
    side: ScreenRect,
    transport: ScreenRect,
}

struct SideLayout {
    fields: PoseFields,
    odom: ScreenRect,
    mcl: ScreenRect,
    beams: [ScreenRect; 3],
    reload: ScreenRect,
    name: ScreenRect,
    save: ScreenRect,
    rename: ScreenRect,
    search: ScreenRect,
    rows: Vec<SaveRow>,
    true_y: f32,
    mcl_y: f32,
    detail_y: f32,
    hint_y: f32,
    status_y: f32,
}

impl SideLayout {
    fn hit_delete(&self, x: f32, y: f32) -> Option<String> {
        self.rows
            .iter()
            .find(|row| row.delete.w > 0.0 && row.delete.contains(x, y))
            .map(|row| row.id.clone())
    }

    fn hit_open(&self, x: f32, y: f32) -> Option<String> {
        self.rows
            .iter()
            .find(|row| row.open.contains(x, y))
            .map(|row| row.id.clone())
    }
}

fn shell_layout(mode: AppMode) -> Shell {
    if mode == AppMode::Settings {
        return Shell {
            field: ScreenRect {
                x: 0.0,
                y: TOP_BAR,
                w: screen_width(),
                h: (screen_height() - TOP_BAR).max(1.0),
            },
            side: ScreenRect {
                x: 0.0,
                y: 0.0,
                w: 0.0,
                h: 0.0,
            },
            transport: ScreenRect {
                x: 0.0,
                y: 0.0,
                w: 0.0,
                h: 0.0,
            },
        };
    }
    let transport_h = if mode == AppMode::Playback {
        PLAYBACK_BAR
    } else {
        0.0
    };
    let graph_top = screen_height() - GRAPH_HEIGHT;
    let field = ScreenRect {
        x: 0.0,
        y: TOP_BAR,
        w: screen_width() - SIDEBAR_W,
        h: (graph_top - TOP_BAR - transport_h).max(1.0),
    };
    Shell {
        field,
        side: ScreenRect {
            x: field.w,
            y: TOP_BAR,
            w: SIDEBAR_W,
            h: (graph_top - TOP_BAR).max(1.0),
        },
        transport: ScreenRect {
            x: 0.0,
            y: field.y + field.h,
            w: field.w,
            h: transport_h,
        },
    }
}

const SD_ROW: &str = "*sd";

fn side_layout(
    side: &ScreenRect,
    playback: bool,
    from_sd: bool,
    saves: &[library::SavedPlayback],
    query: &str,
    menu_open: bool,
) -> SideLayout {
    let x = side.x + 16.0;
    let w = (side.w - 32.0).max(40.0);
    let row_h = 28.0;
    let mut y = side.y + 46.0;
    let true_y = y;
    y += 20.0;
    let mcl_y = y;
    y += 20.0;
    let detail_y = y;
    if !playback {
        y += 20.0;
    }
    let hint_y = y;
    y += 34.0;
    let box_x = x + 76.0;
    let box_w = (w - 76.0).max(80.0);
    let x_field = ScreenRect {
        x: box_x,
        y,
        w: box_w,
        h: row_h,
    };
    y += row_h + 8.0;
    let y_field = ScreenRect {
        x: box_x,
        y,
        w: box_w,
        h: row_h,
    };
    y += row_h + 8.0;
    let heading = ScreenRect {
        x: box_x,
        y,
        w: box_w,
        h: row_h,
    };
    y += row_h + 10.0;
    let (set, kidnap) = if playback {
        y += 28.0;
        (
            ScreenRect {
                x: 0.0,
                y: 0.0,
                w: 0.0,
                h: 0.0,
            },
            ScreenRect {
                x: 0.0,
                y: 0.0,
                w: 0.0,
                h: 0.0,
            },
        )
    } else {
        let set = ScreenRect {
            x,
            y,
            w: 118.0,
            h: row_h,
        };
        let kidnap = ScreenRect {
            x: x + 130.0,
            y: y + 4.0,
            w: (w - 130.0).max(40.0),
            h: 20.0,
        };
        y += row_h + 28.0;
        (set, kidnap)
    };
    let half = (w - 8.0) * 0.5;
    let odom = ScreenRect {
        x,
        y,
        w: half,
        h: row_h,
    };
    let mcl = ScreenRect {
        x: x + half + 8.0,
        y,
        w: half,
        h: row_h,
    };
    y += row_h + 28.0;
    let mut beams = [ScreenRect {
        x: 0.0,
        y: 0.0,
        w: 0.0,
        h: 0.0,
    }; 3];
    let mut reload = beams[0];
    let mut name = beams[0];
    let mut save = beams[0];
    let mut rename = beams[0];
    let mut search = beams[0];
    let mut status_y = 0.0;
    let mut rows = Vec::new();
    if playback {
        let beam_w = (w - 16.0) / 3.0;
        for index in 0..3 {
            beams[index] = ScreenRect {
                x: x + index as f32 * (beam_w + 8.0),
                y,
                w: beam_w,
                h: row_h,
            };
        }
        y += row_h + 28.0;
        search = ScreenRect { x, y, w, h: row_h };
        y += row_h + 8.0;
        let menu_y = y;
        if from_sd {
            reload = ScreenRect { x, y, w, h: row_h };
            y += row_h + 8.0;
            name = ScreenRect { x, y, w, h: row_h };
            y += row_h + 8.0;
            save = ScreenRect { x, y, w, h: row_h };
            y += row_h + 6.0;
        } else {
            name = ScreenRect { x, y, w, h: row_h };
            y += row_h + 8.0;
            rename = ScreenRect { x, y, w, h: row_h };
            y += row_h + 6.0;
        }
        status_y = y + 16.0;
        if menu_open {
            let mut row_y = menu_y;
            if row_y + 44.0 <= side.y + side.h - 6.0 {
                rows.push(SaveRow {
                    id: SD_ROW.to_string(),
                    open: ScreenRect {
                        x,
                        y: row_y,
                        w,
                        h: 44.0,
                    },
                    delete: ScreenRect {
                        x: 0.0,
                        y: 0.0,
                        w: 0.0,
                        h: 0.0,
                    },
                });
                row_y += 44.0;
            }
            for saved in saves
                .iter()
                .filter(|saved| name_matches(&saved.name, query))
            {
                if row_y + 44.0 > side.y + side.h - 6.0 {
                    break;
                }
                rows.push(SaveRow {
                    id: saved.id.clone(),
                    open: ScreenRect {
                        x,
                        y: row_y,
                        w: w - 36.0,
                        h: 44.0,
                    },
                    delete: ScreenRect {
                        x: x + w - 32.0,
                        y: row_y + 6.0,
                        w: 32.0,
                        h: 32.0,
                    },
                });
                row_y += 44.0;
            }
        }
    }
    SideLayout {
        fields: PoseFields {
            x: x_field,
            y: y_field,
            heading,
            set,
            kidnap,
        },
        odom,
        mcl,
        beams,
        reload,
        name,
        save,
        rename,
        search,
        rows,
        true_y,
        mcl_y,
        detail_y,
        hint_y,
        status_y,
    }
}

fn name_matches(name: &str, query: &str) -> bool {
    let query = query.trim();
    query.is_empty() || name.to_lowercase().contains(&query.to_lowercase())
}

fn draw_sidebar(
    side: &ScreenRect,
    layout: &SideLayout,
    robot: &Robot,
    filter: &MCL<PARTICLES>,
    form: &PoseFormState,
    detail: &str,
    hint: &str,
    starting_pose: bool,
    show_odom: bool,
    show_mcl: bool,
    beams: BeamDraw,
    library: &LibraryUi,
    origin: &PlaybackOrigin,
    playback: bool,
) {
    draw_rectangle(
        side.x,
        side.y,
        side.w,
        side.h,
        Color::from_rgba(22, 25, 31, 255),
    );
    draw_line(
        side.x,
        side.y,
        side.x,
        side.y + side.h,
        1.0,
        Color::from_rgba(58, 66, 78, 255),
    );
    let label = Color::from_rgba(150, 158, 170, 255);
    draw_text("Pose", side.x + 16.0, side.y + 24.0, 18.0, label);
    draw_text(
        &format!(
            "True  {:6.1}  {:6.1}  {:5.1}°",
            robot.pose.x,
            robot.pose.y,
            wrap_degrees(robot.pose.heading)
        ),
        side.x + 16.0,
        layout.true_y,
        16.0,
        Color::from_rgba(140, 190, 235, 255),
    );
    draw_text(
        &format!(
            "MCL   {:6.1}  {:6.1}  {:5.1}°",
            filter.average_pose.x,
            filter.average_pose.y,
            wrap_degrees(filter.average_pose.heading)
        ),
        side.x + 16.0,
        layout.mcl_y,
        16.0,
        Color::from_rgba(255, 160, 80, 255),
    );
    if !playback && !detail.is_empty() {
        draw_text(
            detail,
            side.x + 16.0,
            layout.detail_y,
            15.0,
            Color::from_rgba(190, 190, 190, 255),
        );
    }
    if !hint.is_empty() {
        draw_text(
            hint,
            side.x + 16.0,
            layout.hint_y,
            14.0,
            Color::from_rgba(255, 214, 120, 255),
        );
    }
    draw_pose_form(form, &layout.fields, starting_pose);
    draw_text("View", side.x + 16.0, layout.odom.y - 10.0, 18.0, label);
    let on = Color::from_rgba(32, 112, 224, 255);
    let off = Color::from_rgba(48, 54, 64, 255);
    draw_button(
        &layout.odom,
        if show_odom { "Show odom" } else { "Odom off" },
        if show_odom { on } else { off },
        BLUE_BUTTON_HOVER,
    );
    draw_button(
        &layout.mcl,
        if show_mcl { "Show MCL" } else { "MCL off" },
        if show_mcl { on } else { off },
        BLUE_BUTTON_HOVER,
    );
    if !playback {
        return;
    }
    draw_text(
        "Beams",
        side.x + 16.0,
        layout.beams[0].y - 10.0,
        18.0,
        label,
    );
    let beam_labels = ["odom", "mcl", "both"];
    for (index, rect) in layout.beams.iter().enumerate() {
        let selected = BeamDraw::ALL[index] == beams;
        draw_button(
            rect,
            beam_labels[index],
            if selected {
                Color::from_rgba(48, 120, 72, 255)
            } else {
                off
            },
            Color::from_rgba(72, 156, 110, 255),
        );
    }
    draw_text(
        "Showing",
        side.x + 16.0,
        layout.search.y - 10.0,
        18.0,
        label,
    );
    draw_source_box(layout, library, origin);
    if layout.reload.w > 0.0 {
        draw_button(&layout.reload, "Reload", EXPORT_BUTTON, EXPORT_BUTTON_HOVER);
    }
    if layout.name.w > 0.0 {
        let naming_a_save = matches!(origin, PlaybackOrigin::Sd);
        if library.name.is_empty() && !library.name_focus {
            draw_pose_box(&layout.name, "", false);
            draw_text(
                if naming_a_save {
                    "name this save"
                } else {
                    "new name"
                },
                layout.name.x + 8.0,
                layout.name.y + 18.0,
                16.0,
                Color::from_rgba(140, 146, 156, 255),
            );
        } else {
            draw_pose_box(&layout.name, &library.name, library.name_focus);
        }
    }
    if layout.save.w > 0.0 {
        draw_button(
            &layout.save,
            "Save playback",
            BLUE_BUTTON,
            BLUE_BUTTON_HOVER,
        );
    }
    if layout.rename.w > 0.0 {
        draw_button(&layout.rename, "Rename", EXPORT_BUTTON, EXPORT_BUTTON_HOVER);
    }
    let note_showing =
        !library.note.is_empty() && (library.note_until <= 0.0 || get_time() < library.note_until);
    let status = if note_showing {
        library.note.clone()
    } else {
        match origin {
            PlaybackOrigin::Sd => "showing the SD card".to_string(),
            PlaybackOrigin::Saved(id) => library
                .saves
                .iter()
                .find(|saved| saved.id == *id)
                .map(|saved| format!("showing {}", saved.name))
                .unwrap_or_else(|| format!("showing {id}")),
        }
    };
    draw_text(
        &status,
        side.x + 16.0,
        layout.status_y,
        14.0,
        Color::from_rgba(255, 214, 120, 255),
    );
    if !library.menu_open {
        return;
    }
    let saves_shown = layout.rows.iter().any(|row| row.id != SD_ROW);
    if !saves_shown && !library.query.trim().is_empty() {
        draw_text(
            "No matching playbacks",
            layout.search.x + 8.0,
            layout
                .rows
                .first()
                .map(|row| row.open.y + row.open.h + 18.0)
                .unwrap_or(layout.search.y + layout.search.h + 22.0),
            15.0,
            Color::from_rgba(170, 178, 190, 255),
        );
    }
    for row in &layout.rows {
        let selected = match origin {
            PlaybackOrigin::Sd => row.id == SD_ROW,
            PlaybackOrigin::Saved(id) => row.id == *id,
        };
        draw_rectangle(
            row.open.x,
            row.open.y,
            layout.search.w,
            row.open.h,
            if selected {
                Color::from_rgba(36, 72, 120, 255)
            } else {
                Color::from_rgba(32, 38, 48, 255)
            },
        );
        if row.id == SD_ROW {
            draw_text("SD card", row.open.x + 8.0, row.open.y + 18.0, 16.0, WHITE);
            draw_text(
                "log on the card",
                row.open.x + 8.0,
                row.open.y + 36.0,
                14.0,
                Color::from_rgba(170, 178, 190, 255),
            );
            continue;
        }
        let Some(saved) = library.saves.iter().find(|saved| saved.id == row.id) else {
            continue;
        };
        draw_text(
            &saved.name,
            row.open.x + 8.0,
            row.open.y + 18.0,
            16.0,
            WHITE,
        );
        draw_text(
            &library::format_created(saved.created),
            row.open.x + 8.0,
            row.open.y + 36.0,
            14.0,
            Color::from_rgba(170, 178, 190, 255),
        );
        draw_button(
            &row.delete,
            "x",
            Color::from_rgba(120, 48, 48, 255),
            Color::from_rgba(180, 70, 70, 255),
        );
    }
}

fn search_fill() -> Color {
    Color::from_rgba(78, 86, 98, 255)
}

fn draw_source_box(layout: &SideLayout, library: &LibraryUi, origin: &PlaybackOrigin) {
    let fill = search_fill();
    if library.menu_open || library.search_focus {
        if library.query.is_empty() {
            draw_text_box(&layout.search, "", true, fill);
            draw_text(
                "filter",
                layout.search.x + 8.0,
                layout.search.y + 18.0,
                16.0,
                Color::from_rgba(210, 216, 224, 255),
            );
        } else {
            draw_text_box(&layout.search, &library.query, true, fill);
        }
        draw_dropdown_arrow(&layout.search, fill);
        return;
    }
    let shown = match origin {
        PlaybackOrigin::Sd => "SD card".to_string(),
        PlaybackOrigin::Saved(id) => library
            .saves
            .iter()
            .find(|saved| saved.id == *id)
            .map(|saved| saved.name.clone())
            .unwrap_or_else(|| id.clone()),
    };
    draw_text_box(&layout.search, &shown, false, fill);
    draw_dropdown_arrow(&layout.search, fill);
}

fn draw_dropdown_arrow(rect: &ScreenRect, fill: Color) {
    let pad = 28.0;
    draw_rectangle(
        rect.x + rect.w - pad,
        rect.y + 3.0,
        pad - 3.0,
        rect.h - 6.0,
        fill,
    );
    draw_line(
        rect.x + rect.w - pad,
        rect.y + 6.0,
        rect.x + rect.w - pad,
        rect.y + rect.h - 6.0,
        1.5,
        Color::from_rgba(120, 130, 145, 255),
    );
    let tip_x = rect.x + rect.w - 14.0;
    let mid_y = rect.y + rect.h * 0.5;
    draw_triangle(
        vec2(tip_x - 7.0, mid_y - 4.0),
        vec2(tip_x + 7.0, mid_y - 4.0),
        vec2(tip_x, mid_y + 5.0),
        Color::from_rgba(230, 236, 245, 255),
    );
}

fn draw_robot_image(view: &View, pose: Pose, scene: &Scene) {
    let Some(texture) = scene.picture else {
        return;
    };
    let width_in = scene.tuning.image_width as f32;
    let height_in = width_in * scene.aspect.max(0.05);
    let center = local_to_world(
        pose,
        scene.tuning.image_offset_x,
        scene.tuning.image_offset_y,
    );
    let screen = view.map(center.0, center.1);
    let w = width_in * view.scale;
    let h = height_in * view.scale;
    let rotation =
        (scene.tuning.image_rotation as f32 - pose.heading.as_degrees() as f32).to_radians();
    draw_texture_ex(
        texture,
        screen.x - w * 0.5,
        screen.y - h * 0.5,
        Color::new(1.0, 1.0, 1.0, scene.tuning.image_opacity.clamp(0.0, 1.0)),
        DrawTextureParams {
            dest_size: Some(vec2(w, h)),
            rotation,
            pivot: Some(screen),
            ..Default::default()
        },
    );
}

fn load_robot_picture(path: &str) -> Result<(Option<Texture2D>, f32), String> {
    if path.trim().is_empty() {
        return Ok((None, 1.0));
    }
    let bytes = std::fs::read(path).map_err(|err| format!("image: {err}"))?;
    let image =
        Image::from_file_with_format(&bytes, None).map_err(|err| format!("image: {err}"))?;
    if image.width == 0 || image.height == 0 {
        return Err("image is empty".to_string());
    }
    let aspect = image.height as f32 / image.width as f32;
    let texture = Texture2D::from_image(&image);
    texture.set_filter(FilterMode::Linear);
    Ok((Some(texture), aspect))
}

fn reload_shown(
    origin: &PlaybackOrigin,
    playback: &mut Option<PlaybackSession<PARTICLES>>,
    pose_form: &mut PoseFormState,
    robot: &mut Robot,
    saved_start: &mut Pose,
    noise: f64,
    playback_error: &mut String,
    accrued_ms: &mut f64,
    playing: &mut bool,
    trace: &mut ErrorTrace,
) {
    let loaded = match origin {
        PlaybackOrigin::Sd => playback::load_default().map(|log| (log, None)),
        PlaybackOrigin::Saved(id) => library::load(id).map(|(log, start)| (log, Some(start))),
    };
    match loaded {
        Ok((log, stored)) => {
            let start = match stored {
                Some(pose) => {
                    pose_form.write_pose(pose);
                    robot.pose = pose;
                    *saved_start = pose;
                    pose
                }
                None => form_pose(pose_form, robot.pose),
            };
            *playback = Some(PlaybackSession::start(log, start, noise));
            playback_error.clear();
            *accrued_ms = 0.0;
            *playing = false;
            trace.clear();
        }
        Err(err) => *playback_error = err,
    }
}

fn save_named_playback(
    library: &mut LibraryUi,
    session: Option<&PlaybackSession<PARTICLES>>,
    pose_form: &PoseFormState,
    saved_start: Pose,
    playback_error: &mut String,
) {
    let Some(session) = session else {
        library.note = "load a playback first".to_string();
        library.note_until = 0.0;
        return;
    };
    let start = committed_start(pose_form).unwrap_or(saved_start);
    match library::save(&library.name, &session.log, start) {
        Ok(saved) => {
            library.note = format!("saved {}", saved.name);
            library.note_until = 0.0;
            library.saves = library::list();
            library.name_focus = false;
            playback_error.clear();
        }
        Err(err) => {
            library.note = err;
            library.note_until = 0.0;
        }
    }
}

fn rename_shown(library: &mut LibraryUi, origin: &PlaybackOrigin) {
    let PlaybackOrigin::Saved(id) = origin else {
        library.note = "open a saved playback to rename it".to_string();
        library.note_until = 0.0;
        return;
    };
    match library::rename(id, &library.name) {
        Ok(name) => {
            library.name = name.clone();
            library.note = format!("renamed to {name}");
            library.note_until = get_time() + 1.0;
            library.saves = library::list();
            library.name_focus = false;
        }
        Err(err) => {
            library.note = err;
            library.note_until = 0.0;
        }
    }
}

fn open_saved(
    id: &str,
    playback: &mut Option<PlaybackSession<PARTICLES>>,
    pose_form: &mut PoseFormState,
    robot: &mut Robot,
    saved_start: &mut Pose,
    noise: f64,
    playback_error: &mut String,
    accrued_ms: &mut f64,
    playing: &mut bool,
    trace: &mut ErrorTrace,
) -> bool {
    match library::load(id) {
        Ok((log, start)) => {
            pose_form.write_pose(start);
            robot.pose = start;
            *saved_start = start;
            *playback = Some(PlaybackSession::start(log, start, noise));
            playback_error.clear();
            *accrued_ms = 0.0;
            *playing = false;
            trace.clear();
            true
        }
        Err(err) => {
            *playback_error = err;
            false
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum AppMode {
    Sim,
    Playback,
    Settings,
}

fn committed_start(form: &PoseFormState) -> Option<Pose> {
    let x = form.x.parse::<f64>().ok()?;
    let y = form.y.parse::<f64>().ok()?;
    let heading = form.heading.parse::<f64>().ok()?;
    if x.is_finite() && y.is_finite() && heading.is_finite() {
        Some(Pose::new(x, y, Angle::from_degrees(heading)))
    } else {
        None
    }
}

fn form_pose(form: &PoseFormState, fallback: Pose) -> Pose {
    match (
        form.x.parse::<f64>(),
        form.y.parse::<f64>(),
        form.heading.parse::<f64>(),
    ) {
        (Ok(x), Ok(y), Ok(heading)) => Pose::new(x, y, Angle::from_degrees(heading)),
        _ => fallback,
    }
}

fn focus_pose_field(form: &mut PoseFormState, fields: &PoseFields, x: f32, y: f32) -> bool {
    if fields.x.contains(x, y) {
        form.focus = Some(PoseField::X);
    } else if fields.y.contains(x, y) {
        form.focus = Some(PoseField::Y);
    } else if fields.heading.contains(x, y) {
        form.focus = Some(PoseField::Heading);
    } else {
        return false;
    }
    true
}

fn apply_pose_form(
    form: &mut PoseFormState,
    robot: &mut Robot,
    mode: AppMode,
    playback: &mut Option<PlaybackSession<PARTICLES>>,
    snap_belief: &mut bool,
    pose_set: &mut bool,
    kidnap: &mut Option<(f64, f64)>,
    accrued_ms: &mut f64,
    playing: &mut bool,
    trace: &mut ErrorTrace,
) {
    let Some(is_kidnap) = form.apply(robot) else {
        return;
    };
    if mode == AppMode::Playback {
        if let Some(session) = playback.as_mut() {
            session.restart(robot.pose);
            *accrued_ms = 0.0;
            *playing = false;
            trace.clear();
        }
    } else {
        *snap_belief = !is_kidnap;
        *pose_set = true;
        *kidnap = None;
    }
}

fn slider_time(slider: &ScreenRect, mouse_x: f32, duration_ms: f64) -> f64 {
    if slider.w <= 1.0 || duration_ms <= 0.0 {
        return 0.0;
    }
    let t = ((mouse_x - slider.x) / slider.w).clamp(0.0, 1.0);
    t as f64 * duration_ms
}

struct Tabs {
    sim: ScreenRect,
    playback: ScreenRect,
    settings: ScreenRect,
}

fn tab_layout() -> Tabs {
    let y = 12.0;
    let h = 40.0;
    Tabs {
        sim: ScreenRect {
            x: 20.0,
            y,
            w: 128.0,
            h,
        },
        playback: ScreenRect {
            x: 160.0,
            y,
            w: 168.0,
            h,
        },
        settings: ScreenRect {
            x: 340.0,
            y,
            w: 156.0,
            h,
        },
    }
}

struct Transport {
    play: ScreenRect,
    speeds: [ScreenRect; 5],
    slider: ScreenRect,
}

fn transport_layout(band: &ScreenRect) -> Transport {
    let y = band.y + 8.0;
    let h = 28.0;
    let play = ScreenRect {
        x: band.x + 12.0,
        y,
        w: 78.0,
        h,
    };
    let mut speeds = [ScreenRect {
        x: 0.0,
        y,
        w: 54.0,
        h,
    }; 5];
    let mut x = play.x + play.w + 10.0;
    for speed in &mut speeds {
        speed.x = x;
        x += 60.0;
    }
    Transport {
        play,
        speeds,
        slider: ScreenRect {
            x: band.x + 12.0,
            y: band.y + 44.0,
            w: (band.w - 24.0).max(1.0),
            h: 16.0,
        },
    }
}

fn draw_tabs(tabs: &Tabs, mode: AppMode) {
    draw_rectangle(
        0.0,
        0.0,
        screen_width(),
        TOP_BAR,
        Color::from_rgba(16, 20, 28, 255),
    );
    draw_rectangle(
        0.0,
        TOP_BAR - 3.0,
        screen_width(),
        3.0,
        Color::from_rgba(48, 96, 168, 255),
    );
    draw_mode_tab(&tabs.sim, "Sim", mode == AppMode::Sim);
    draw_mode_tab(&tabs.playback, "Playback", mode == AppMode::Playback);
    draw_mode_tab(&tabs.settings, "Settings", mode == AppMode::Settings);
    let title = "MCL Field Simulator";
    let dimensions = measure_text(title, None, 20, 1.0);
    draw_text(
        title,
        screen_width() - dimensions.width - 22.0,
        TOP_BAR * 0.5 + dimensions.offset_y - dimensions.height * 0.5,
        20.0,
        Color::from_rgba(186, 198, 214, 255),
    );
}

fn draw_mode_tab(rect: &ScreenRect, label: &str, selected: bool) {
    let fill = if selected {
        Color::from_rgba(32, 112, 224, 255)
    } else {
        Color::from_rgba(36, 42, 52, 255)
    };
    draw_rectangle(rect.x, rect.y, rect.w, rect.h, fill);
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        1.0,
        Color::from_rgba(170, 200, 230, 255),
    );
    draw_centered_label(rect.x, rect.y, rect.w, rect.h, label, 22.0, WHITE);
}

fn draw_transport(
    band: &ScreenRect,
    transport: &Transport,
    playing: bool,
    speed_index: usize,
    clock_ms: f64,
    duration_ms: f64,
    status: &str,
) {
    draw_rectangle(
        band.x,
        band.y,
        band.w,
        band.h,
        Color::from_rgba(16, 20, 28, 255),
    );
    draw_rectangle(
        band.x,
        band.y,
        band.w,
        2.0,
        Color::from_rgba(48, 96, 168, 255),
    );
    draw_button(
        &transport.play,
        if playing { "Pause" } else { "Play" },
        Color::from_rgba(32, 112, 224, 255),
        Color::from_rgba(72, 156, 255, 255),
    );
    let labels = ["0.25x", "0.5x", "1x", "2x", "4x"];
    for (index, rect) in transport.speeds.iter().enumerate() {
        let selected = index == speed_index;
        draw_rectangle(
            rect.x,
            rect.y,
            rect.w,
            rect.h,
            if selected {
                Color::from_rgba(32, 112, 224, 255)
            } else {
                Color::from_rgba(36, 42, 52, 255)
            },
        );
        draw_rectangle_lines(
            rect.x,
            rect.y,
            rect.w,
            rect.h,
            1.0,
            Color::from_rgba(170, 200, 230, 255),
        );
        draw_centered_label(rect.x, rect.y, rect.w, rect.h, labels[index], 16.0, WHITE);
    }
    if !status.is_empty() {
        let size = 16.0;
        let dimensions = measure_text(status, None, size as u16, 1.0);
        draw_text(
            status,
            band.x + band.w - dimensions.width - 16.0,
            transport.play.y + transport.play.h * 0.5 + dimensions.offset_y
                - dimensions.height * 0.5,
            size,
            Color::from_rgba(190, 190, 190, 255),
        );
    }

    let fraction = if duration_ms <= 0.0 {
        0.0
    } else {
        (clock_ms / duration_ms).clamp(0.0, 1.0) as f32
    };
    draw_rectangle(
        transport.slider.x,
        transport.slider.y,
        transport.slider.w,
        transport.slider.h,
        Color::from_rgba(36, 42, 52, 255),
    );
    draw_rectangle(
        transport.slider.x,
        transport.slider.y,
        transport.slider.w * fraction,
        transport.slider.h,
        Color::from_rgba(255, 170, 80, 255),
    );
    draw_rectangle_lines(
        transport.slider.x,
        transport.slider.y,
        transport.slider.w,
        transport.slider.h,
        1.0,
        Color::from_rgba(120, 130, 145, 255),
    );
}

fn sensor_due(accum: &mut f64, dt: f64, period: f64) -> bool {
    *accum += dt;
    if *accum >= period {
        *accum -= period;
        true
    } else {
        false
    }
}

fn drive_axis(
    positive_a: KeyCode,
    positive_b: KeyCode,
    negative_a: KeyCode,
    negative_b: KeyCode,
) -> f64 {
    let mut value = 0.0;
    if is_key_down(positive_a) || is_key_down(positive_b) {
        value += 1.0;
    }
    if is_key_down(negative_a) || is_key_down(negative_b) {
        value -= 1.0;
    }
    value
}

fn integrate_motion(
    robot: &mut Robot,
    forward: f64,
    turn: f64,
    dt: f64,
    linear_speed: f64,
    turn_speed_deg: f64,
    inset: f64,
) -> CartesianVector {
    let d_heading = Angle::from_degrees(turn * turn_speed_deg * dt);
    let mid_heading = robot.pose.heading + Angle::from_radians(d_heading.as_radians() * 0.5);
    let delta = CartesianVector::new(forward * linear_speed * dt, 0.0).rotate(mid_heading);

    let new_x = (robot.pose.x + delta.x).clamp(inset, FIELD_WIDTH - inset);
    let new_y = (robot.pose.y + delta.y).clamp(inset, FIELD_HEIGHT - inset);
    let applied = CartesianVector::new(new_x - robot.pose.x, new_y - robot.pose.y);
    robot.pose.x = new_x;
    robot.pose.y = new_y;
    robot.pose.heading = robot.pose.heading + d_heading;
    applied
}

fn robot_contains(pose: Pose, point: (f64, f64), tuning: &tuning::Tuning) -> bool {
    let local = CartesianVector::new(point.0 - pose.x, point.1 - pose.y)
        .rotate(Angle::from_radians(-pose.heading.as_radians()));
    (tuning.body_min_x()..=tuning.body_max_x()).contains(&local.x)
        && (tuning.body_min_y()..=tuning.body_max_y()).contains(&local.y)
}

fn chassis_inset(tuning: &tuning::Tuning) -> f64 {
    let reach = (tuning.body_min_x().abs().max(tuning.body_max_x().abs()))
        .hypot(tuning.body_min_y().abs().max(tuning.body_max_y().abs()));
    reach.clamp(1.0, FIELD_WIDTH.min(FIELD_HEIGHT) * 0.45)
}

fn pose_error(robot: &Robot, filter: &MCL<PARTICLES>) -> f64 {
    let dx = robot.pose.x - filter.average_pose.x;
    let dy = robot.pose.y - filter.average_pose.y;
    (dx * dx + dy * dy).sqrt()
}

fn on_field(point: (f64, f64)) -> bool {
    (0.0..=FIELD_WIDTH).contains(&point.0) && (0.0..=FIELD_HEIGHT).contains(&point.1)
}

fn clamp_to_field(point: (f64, f64)) -> (f64, f64) {
    (
        point.0.clamp(0.0, FIELD_WIDTH),
        point.1.clamp(0.0, FIELD_HEIGHT),
    )
}

fn draw_frame(
    robot: &Robot,
    filter: &MCL<PARTICLES>,
    view: &View,
    obstacles: &[FieldRect],
    drag_rect: Option<FieldRect>,
    kidnapped: bool,
    trace: &ErrorTrace,
    graph: &GraphLayout,
    beams: BeamDraw,
    field_image: Option<&Texture2D>,
    field_opacity: f32,
    playback_route: Option<(&[(f64, f64)], f64)>,
    scene: &Scene,
) {
    clear_background(Color::from_rgba(18, 20, 24, 255));
    draw_field(view, field_image, field_opacity);
    for obstacle in obstacles {
        draw_field_rect(
            view,
            *obstacle,
            Color::from_rgba(170, 64, 64, 210),
            Color::from_rgba(255, 150, 140, 255),
        );
    }
    if let Some(rect) = drag_rect {
        draw_field_rect(
            view,
            rect,
            Color::from_rgba(170, 64, 64, 90),
            Color::from_rgba(255, 190, 170, 255),
        );
    }
    if scene.tuning.show_mcl {
        draw_particles(view, filter);
    }
    let image_pose = if scene.tuning.show_odom {
        Some(robot.pose)
    } else if scene.tuning.show_mcl {
        Some(filter.average_pose)
    } else {
        None
    };
    if let Some(pose) = image_pose {
        draw_robot_image(view, pose, scene);
    }
    if scene.tuning.show_odom {
        draw_robot(
            view,
            robot.pose,
            scene.tuning,
            if kidnapped {
                Color::from_rgba(255, 220, 120, 255)
            } else {
                Color::from_rgba(90, 170, 235, 210)
            },
            Some(Color::from_rgba(70, 150, 220, 160)),
            WHITE,
        );
    }
    if scene.tuning.show_mcl {
        draw_robot(
            view,
            filter.average_pose,
            scene.tuning,
            Color::from_rgba(255, 140, 50, 255),
            None,
            Color::from_rgba(255, 170, 80, 255),
        );
    }
    draw_beams(view, filter, robot.pose, filter.average_pose, beams);
    draw_error_graph(trace, graph, playback_route);
}

fn draw_field(view: &View, image: Option<&Texture2D>, opacity: f32) {
    let origin = view.map(0.0, 0.0);
    let far = view.map(FIELD_WIDTH, FIELD_HEIGHT);
    draw_rectangle(
        origin.x,
        far.y,
        far.x - origin.x,
        origin.y - far.y,
        Color::from_rgba(36, 48, 42, 255),
    );
    if let Some(texture) = image {
        let alpha = opacity.clamp(0.0, 1.0);
        if alpha > 0.0 {
            let top_left = view.map(-FIELD_WALL_INCHES, FIELD_HEIGHT + FIELD_WALL_INCHES);
            let size = FIELD_IMAGE_INCHES as f32 * view.scale;
            draw_texture_ex(
                texture,
                top_left.x,
                top_left.y,
                Color::new(1.0, 1.0, 1.0, alpha),
                DrawTextureParams {
                    dest_size: Some(vec2(size, size)),
                    ..Default::default()
                },
            );
        }
    }
    draw_rectangle_lines(
        origin.x,
        far.y,
        far.x - origin.x,
        origin.y - far.y,
        3.0,
        Color::from_rgba(220, 225, 220, 255),
    );
}

fn draw_field_rect(view: &View, rect: FieldRect, fill: Color, outline: Color) {
    let min = view.map(rect.min_x, rect.min_y);
    let max = view.map(rect.max_x, rect.max_y);
    draw_rectangle(min.x, max.y, max.x - min.x, min.y - max.y, fill);
    draw_rectangle_lines(min.x, max.y, max.x - min.x, min.y - max.y, 2.0, outline);
}

/// High weight draws solid. `min_weight` is a dim speck, `max_weight` is nearly opaque.
fn weight_alpha(weight: f64, min_weight: f64, max_weight: f64) -> u8 {
    if !weight.is_finite() || !(max_weight > min_weight) {
        return 180;
    }
    let t = ((weight - min_weight) / (max_weight - min_weight)).clamp(0.0, 1.0);
    (28.0 + t * (255.0 - 28.0)).round() as u8
}

fn draw_particles(view: &View, filter: &MCL<PARTICLES>) {
    let mut min_weight = f64::MAX;
    let mut max_weight = f64::MIN;
    for particle in &filter.particles {
        min_weight = min_weight.min(particle.weight);
        max_weight = max_weight.max(particle.weight);
    }
    let mut order: Vec<usize> = (0..filter.particles.len()).collect();
    order.sort_by(|&a, &b| {
        filter.particles[a]
            .weight
            .partial_cmp(&filter.particles[b].weight)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    for index in order {
        let particle = &filter.particles[index];
        let point = view.map(particle.x, particle.y);
        let color = Color::from_rgba(
            255,
            214,
            80,
            weight_alpha(particle.weight, min_weight, max_weight),
        );
        draw_circle(point.x, point.y, 2.0, color);
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum BeamDraw {
    Odometry,
    Mcl,
    Both,
}

impl BeamDraw {
    const ALL: [BeamDraw; 3] = [BeamDraw::Odometry, BeamDraw::Mcl, BeamDraw::Both];
}

fn draw_beams(view: &View, filter: &MCL<PARTICLES>, odometry: Pose, belief: Pose, beams: BeamDraw) {
    if beams != BeamDraw::Odometry {
        draw_beams_at(view, filter, belief, beams == BeamDraw::Both);
    }
    if beams != BeamDraw::Mcl {
        draw_beams_at(view, filter, odometry, false);
    }
}

fn draw_beams_at(view: &View, filter: &MCL<PARTICLES>, pose: Pose, faded: bool) {
    for (index, sensor) in filter.lidar.sensors.iter().enumerate() {
        let Some((origin, end)) = sensor.beam_from(pose) else {
            continue;
        };
        let mut color = beam_color(index, filter.weight_model.accepts(sensor.size));
        if faded {
            color.a *= 0.45;
        }
        let start = view.map(origin.0, origin.1);
        let stop = view.map(end.0, end.1);
        draw_line(start.x, start.y, stop.x, stop.y, 2.0, color);
        draw_circle(start.x, start.y, 3.5, color);
    }
}

/// Left, front, right, back. A size outside the wall band is drawn dimmer.
fn beam_color(index: usize, wall: bool) -> Color {
    let color = match index {
        0 => Color::from_rgba(80, 220, 140, 255),
        1 => Color::from_rgba(255, 220, 70, 255),
        2 => Color::from_rgba(255, 150, 60, 255),
        _ => Color::from_rgba(230, 90, 130, 255),
    };
    if wall {
        color
    } else {
        Color::new(color.r, color.g, color.b, 80.0 / 255.0)
    }
}

fn draw_robot(
    view: &View,
    pose: Pose,
    tuning: &tuning::Tuning,
    outline: Color,
    fill: Option<Color>,
    front: Color,
) {
    let corners = [
        local_to_world(pose, tuning.body_min_x(), tuning.body_min_y()),
        local_to_world(pose, tuning.body_max_x(), tuning.body_min_y()),
        local_to_world(pose, tuning.body_max_x(), tuning.body_max_y()),
        local_to_world(pose, tuning.body_min_x(), tuning.body_max_y()),
    ]
    .map(|(x, y)| view.map(x, y));

    if let Some(fill) = fill {
        draw_triangle(corners[0], corners[1], corners[2], fill);
        draw_triangle(corners[0], corners[2], corners[3], fill);
    }
    for index in 0..4 {
        let start = corners[index];
        let end = corners[(index + 1) % 4];
        let (color, thickness) = if index == 1 {
            (front, 3.0)
        } else {
            (outline, 2.0)
        };
        draw_line(start.x, start.y, end.x, end.y, thickness, color);
    }

    let mark_base = local_to_world(pose, tuning.body_max_x(), 0.0);
    let mark_tip = local_to_world(pose, tuning.body_max_x() + 2.5, 0.0);
    let base = view.map(mark_base.0, mark_base.1);
    let tip = view.map(mark_tip.0, mark_tip.1);
    draw_line(base.x, base.y, tip.x, tip.y, 2.0, front);
}

fn local_to_world(pose: Pose, x: f64, y: f64) -> (f64, f64) {
    let offset = CartesianVector::new(x, y).rotate(pose.heading);
    (pose.x + offset.x, pose.y + offset.y)
}

fn wrap_degrees(angle: Angle) -> f64 {
    let mut degrees = angle.as_degrees() % 360.0;
    if degrees < 0.0 {
        degrees += 360.0;
    }
    degrees
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PoseField {
    X,
    Y,
    Heading,
}

#[derive(Clone, Copy)]
struct PoseFields {
    x: ScreenRect,
    y: ScreenRect,
    heading: ScreenRect,
    set: ScreenRect,
    kidnap: ScreenRect,
}

struct PoseFormState {
    x: String,
    y: String,
    heading: String,
    focus: Option<PoseField>,
    /// A set with this on only moves the true pose. Off also drops the belief on that pose.
    kidnap: bool,
    error: String,
}

impl PoseFormState {
    fn from_pose(pose: Pose) -> Self {
        let mut form = Self {
            x: String::new(),
            y: String::new(),
            heading: String::new(),
            focus: None,
            kidnap: true,
            error: String::new(),
        };
        form.write_pose(pose);
        form
    }

    fn write_pose(&mut self, pose: Pose) {
        self.x = format!("{:.2}", pose.x);
        self.y = format!("{:.2}", pose.y);
        self.heading = format!("{:.1}", wrap_degrees(pose.heading));
    }

    fn active_mut(&mut self) -> Option<&mut String> {
        match self.focus {
            Some(PoseField::X) => Some(&mut self.x),
            Some(PoseField::Y) => Some(&mut self.y),
            Some(PoseField::Heading) => Some(&mut self.heading),
            None => None,
        }
    }

    fn type_keys(&mut self) {
        if is_key_pressed(KeyCode::Tab) {
            self.focus = Some(match self.focus {
                Some(PoseField::X) => PoseField::Y,
                Some(PoseField::Y) => PoseField::Heading,
                _ => PoseField::X,
            });
        }
        if is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete) {
            if let Some(text) = self.active_mut() {
                text.pop();
            }
        }
        while let Some(ch) = get_char_pressed() {
            if ch.is_ascii_digit() || ch == '.' || ch == '-' {
                if let Some(text) = self.active_mut() {
                    if text.len() < 12 {
                        text.push(ch);
                    }
                }
            }
        }
    }

    /// Moves the true pose. `Some(true)` is a kidnap: the belief stays where it was.
    fn apply(&mut self, robot: &mut Robot) -> Option<bool> {
        let Ok(x) = self.x.parse::<f64>() else {
            self.error = "x is not a number".to_string();
            return None;
        };
        let Ok(y) = self.y.parse::<f64>() else {
            self.error = "y is not a number".to_string();
            return None;
        };
        let Ok(heading) = self.heading.parse::<f64>() else {
            self.error = "heading is not a number".to_string();
            return None;
        };
        robot.pose.x = x;
        robot.pose.y = y;
        robot.pose.heading = Angle::from_degrees(heading);
        self.focus = None;
        self.error.clear();
        Some(self.kidnap)
    }
}

fn draw_pose_form(form: &PoseFormState, fields: &PoseFields, starting_pose: bool) {
    draw_pose_box(&fields.x, &form.x, form.focus == Some(PoseField::X));
    draw_pose_box(&fields.y, &form.y, form.focus == Some(PoseField::Y));
    draw_pose_box(
        &fields.heading,
        &form.heading,
        form.focus == Some(PoseField::Heading),
    );
    let label = if starting_pose {
        Color::from_rgba(255, 214, 120, 255)
    } else {
        Color::from_rgba(190, 190, 190, 255)
    };
    let x_name = if starting_pose { "Start X" } else { "X" };
    let y_name = if starting_pose { "Start Y" } else { "Y" };
    let h_name = if starting_pose { "Start H" } else { "H" };
    draw_text(x_name, fields.x.x - 72.0, fields.x.y + 18.0, 15.0, label);
    draw_text(y_name, fields.y.x - 72.0, fields.y.y + 18.0, 15.0, label);
    draw_text(
        h_name,
        fields.heading.x - 72.0,
        fields.heading.y + 18.0,
        15.0,
        label,
    );
    if starting_pose {
        return;
    }

    draw_rectangle(
        fields.set.x,
        fields.set.y,
        fields.set.w,
        fields.set.h,
        Color::from_rgba(48, 72, 104, 255),
    );
    draw_rectangle_lines(
        fields.set.x,
        fields.set.y,
        fields.set.w,
        fields.set.h,
        1.0,
        Color::from_rgba(170, 200, 230, 255),
    );
    draw_centered_label(
        fields.set.x,
        fields.set.y,
        fields.set.w,
        fields.set.h,
        if starting_pose { "Set start" } else { "Set" },
        if starting_pose { 16.0 } else { 18.0 },
        WHITE,
    );

    let box_color = if form.kidnap {
        Color::from_rgba(32, 112, 224, 255)
    } else {
        Color::from_rgba(24, 28, 34, 255)
    };
    draw_rectangle(
        fields.kidnap.x,
        fields.kidnap.y,
        18.0,
        fields.kidnap.h,
        box_color,
    );
    draw_rectangle_lines(
        fields.kidnap.x,
        fields.kidnap.y,
        18.0,
        fields.kidnap.h,
        1.0,
        Color::from_rgba(170, 200, 230, 255),
    );
    if form.error.is_empty() {
        draw_text(
            if form.kidnap { "kidnap" } else { "not kidnap" },
            fields.kidnap.x + 24.0,
            fields.kidnap.y + 14.0,
            16.0,
            Color::from_rgba(190, 190, 190, 255),
        );
    } else {
        draw_text(
            &form.error,
            fields.kidnap.x + 24.0,
            fields.kidnap.y + 14.0,
            15.0,
            Color::from_rgba(255, 140, 120, 255),
        );
    }
}

fn caret_on() -> bool {
    get_time().fract() < 0.5
}

fn draw_pose_box(rect: &ScreenRect, text: &str, focused: bool) {
    draw_text_box(rect, text, focused, Color::from_rgba(24, 28, 34, 255));
}

fn draw_text_box(rect: &ScreenRect, text: &str, focused: bool, fill: Color) {
    draw_rectangle(rect.x, rect.y, rect.w, rect.h, fill);
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        1.5,
        if focused {
            Color::from_rgba(255, 170, 80, 255)
        } else {
            Color::from_rgba(120, 130, 145, 255)
        },
    );
    let mut shown = String::from(text);
    if focused && caret_on() {
        shown.push('_');
    }
    draw_text(&shown, rect.x + 6.0, rect.y + 18.0, 18.0, WHITE);
}

#[derive(Clone, Copy)]
struct ScreenRect {
    x: f32,
    y: f32,
    w: f32,
    h: f32,
}

impl ScreenRect {
    fn contains(&self, x: f32, y: f32) -> bool {
        x >= self.x && x <= self.x + self.w && y >= self.y && y <= self.y + self.h
    }
}

struct GraphLayout {
    plot: ScreenRect,
    clear: ScreenRect,
    button: ScreenRect,
}

fn graph_layout() -> GraphLayout {
    let top = screen_height() - GRAPH_HEIGHT;
    let x = screen_width() - 140.0;
    GraphLayout {
        plot: ScreenRect {
            x: 16.0,
            y: top + 56.0,
            w: screen_width() - 168.0,
            h: GRAPH_HEIGHT - 72.0,
        },
        clear: ScreenRect {
            x,
            y: top + 56.0,
            w: 124.0,
            h: 32.0,
        },
        button: ScreenRect {
            x,
            y: top + 94.0,
            w: 124.0,
            h: 32.0,
        },
    }
}

struct ErrorTrace {
    samples: VecDeque<(f64, f64)>,
    session_sum: f64,
    session_count: u64,
    started: Instant,
    note: String,
    note_until: f64,
}

impl ErrorTrace {
    fn new() -> Self {
        Self {
            samples: VecDeque::new(),
            session_sum: 0.0,
            session_count: 0,
            started: Instant::now(),
            note: String::new(),
            note_until: 0.0,
        }
    }

    fn push(&mut self, error: f64) {
        let t = self.started.elapsed().as_secs_f64();
        self.samples.push_back((t, error));
        self.session_sum += error;
        self.session_count += 1;
        let cutoff = t - ERROR_WINDOW_SECS;
        while self.samples.front().is_some_and(|sample| sample.0 < cutoff) {
            self.samples.pop_front();
        }
    }

    fn session_average(&self) -> f64 {
        if self.session_count == 0 {
            0.0
        } else {
            self.session_sum / self.session_count as f64
        }
    }

    fn now(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    fn export(&mut self) {
        let rows: Vec<(f64, f64)> = self.samples.iter().copied().collect();
        self.export_rows(&rows);
    }

    fn export_rows(&mut self, rows: &[(f64, f64)]) {
        let mut text = String::from("timestamp,error\n");
        for (t, error) in rows {
            text.push_str(&format!("{t:.3},{error:.4}\n"));
        }
        self.note = match std::fs::write("log.txt", text) {
            Ok(()) => "wrote log.txt".to_string(),
            Err(err) => format!("export failed: {err}"),
        };
        self.note_until = self.now() + 2.5;
    }

    fn clear(&mut self) {
        self.samples.clear();
        self.session_sum = 0.0;
        self.session_count = 0;
        self.started = Instant::now();
        self.note = "session cleared".to_string();
        self.note_until = 2.5;
    }
}

/// Absolute change in error from one sample to the next, in inches.
fn error_steps(samples: &[(f64, f64)]) -> Vec<f64> {
    samples
        .iter()
        .zip(samples.iter().skip(1))
        .map(|(prev, next)| (next.1 - prev.1).abs())
        .collect()
}

fn mean_jitter(steps: &[f64]) -> f64 {
    if steps.is_empty() {
        0.0
    } else {
        steps.iter().sum::<f64>() / steps.len() as f64
    }
}

fn median_jitter(mut steps: Vec<f64>) -> f64 {
    if steps.is_empty() {
        return 0.0;
    }
    steps.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mid = steps.len() / 2;
    if steps.len() % 2 == 1 {
        steps[mid]
    } else {
        (steps[mid - 1] + steps[mid]) * 0.5
    }
}

/// Standard deviation of the error samples, in inches. This is the jitter of the trace.
fn error_jitter(errors: impl Iterator<Item = f64> + Clone) -> f64 {
    let count = errors.clone().count();
    if count < 2 {
        return 0.0;
    }
    let mean = errors.clone().sum::<f64>() / count as f64;
    let variance = errors.map(|error| (error - mean).powi(2)).sum::<f64>() / count as f64;
    variance.sqrt()
}

/// Samples whose log time falls in the 60s ending at `end`.
fn samples_in_window(samples: &[(f64, f64)], end: f64) -> Vec<(f64, f64)> {
    let start = (end - ERROR_WINDOW_SECS).max(0.0);
    samples
        .iter()
        .copied()
        .filter(|(t, _)| *t >= start && *t <= end)
        .collect()
}

fn mean_of(samples: &[(f64, f64)]) -> f64 {
    if samples.is_empty() {
        0.0
    } else {
        samples.iter().map(|sample| sample.1).sum::<f64>() / samples.len() as f64
    }
}

fn draw_error_graph(
    trace: &ErrorTrace,
    graph: &GraphLayout,
    playback_route: Option<(&[(f64, f64)], f64)>,
) {
    let top = screen_height() - GRAPH_HEIGHT;
    draw_rectangle(
        0.0,
        top,
        screen_width(),
        GRAPH_HEIGHT,
        Color::from_rgba(14, 16, 20, 255),
    );
    draw_line(
        0.0,
        top,
        screen_width(),
        top,
        1.0,
        Color::from_rgba(60, 64, 72, 255),
    );

    let live: Vec<(f64, f64)> = trace.samples.iter().copied().collect();
    let (window, average, playhead) = if let Some((route, playhead)) = playback_route {
        let seen: Vec<(f64, f64)> = route
            .iter()
            .copied()
            .filter(|(t, _)| *t <= playhead)
            .collect();
        (samples_in_window(&seen, playhead), mean_of(&seen), playhead)
    } else {
        (live, trace.session_average(), trace.now())
    };
    let jitter = error_jitter(window.iter().map(|sample| sample.1));
    let steps = error_steps(&window);
    let mean_jitter = mean_jitter(&steps);
    let median_jitter = median_jitter(steps);
    let average_label = if playback_route.is_some() {
        "route avg"
    } else {
        "session avg"
    };
    let header =
        format!("Error, last 60s     {average_label} {average:5.2} in     jitter {jitter:5.2} in");
    draw_text(
        &header,
        16.0,
        top + 20.0,
        20.0,
        Color::from_rgba(220, 220, 220, 255),
    );
    draw_text(
        &format!("mean jitter {mean_jitter:5.2} in     median jitter {median_jitter:5.2} in"),
        16.0,
        top + 42.0,
        20.0,
        Color::from_rgba(220, 220, 220, 255),
    );

    let plot = &graph.plot;
    draw_rectangle(
        plot.x,
        plot.y,
        plot.w,
        plot.h,
        Color::from_rgba(24, 28, 34, 255),
    );
    draw_rectangle_lines(
        plot.x,
        plot.y,
        plot.w,
        plot.h,
        1.0,
        Color::from_rgba(80, 86, 96, 255),
    );

    let window_start = (playhead - ERROR_WINDOW_SECS).max(0.0);
    let peak = window
        .iter()
        .map(|sample| sample.1)
        .fold(1.0_f64, f64::max)
        .max(1.0);
    let y_max = peak * 1.1;

    if window.len() >= 2 {
        let stride = (window.len() / 400).max(1);
        let mut previous: Option<Vec2> = None;
        for (index, (t, error)) in window.iter().enumerate() {
            if index % stride != 0 && index + 1 != trace.samples.len() {
                continue;
            }
            let x = plot.x + ((*t - window_start) / ERROR_WINDOW_SECS) as f32 * plot.w;
            let y = plot.y + plot.h - (*error / y_max) as f32 * plot.h;
            let point = vec2(
                x.clamp(plot.x, plot.x + plot.w),
                y.clamp(plot.y, plot.y + plot.h),
            );
            if let Some(prev) = previous {
                draw_line(
                    prev.x,
                    prev.y,
                    point.x,
                    point.y,
                    2.0,
                    Color::from_rgba(255, 170, 80, 255),
                );
            }
            previous = Some(point);
        }
    }

    draw_text(
        &format!("{y_max:.1} in"),
        plot.x + 4.0,
        plot.y + 14.0,
        16.0,
        Color::from_rgba(150, 150, 150, 255),
    );
    draw_text(
        "0",
        plot.x + 4.0,
        plot.y + plot.h - 4.0,
        16.0,
        Color::from_rgba(150, 150, 150, 255),
    );

    draw_button(&graph.clear, "Clear", BLUE_BUTTON, BLUE_BUTTON_HOVER);
    draw_button(
        &graph.button,
        if playback_route.is_some() {
            "Export all"
        } else {
            "Export 60s"
        },
        EXPORT_BUTTON,
        EXPORT_BUTTON_HOVER,
    );
    if trace.now() < trace.note_until {
        draw_text(
            &trace.note,
            graph.button.x,
            graph.button.y + graph.button.h + 18.0,
            16.0,
            Color::from_rgba(180, 220, 180, 255),
        );
    }
}

const BLUE_BUTTON: Color = Color::from_rgba(32, 112, 224, 255);
const BLUE_BUTTON_HOVER: Color = Color::from_rgba(72, 156, 255, 255);
const EXPORT_BUTTON: Color = Color::from_rgba(48, 72, 104, 255);
const EXPORT_BUTTON_HOVER: Color = Color::from_rgba(80, 110, 150, 255);

fn draw_button(rect: &ScreenRect, label: &str, fill: Color, hover: Color) {
    let (mouse_x, mouse_y) = mouse_position();
    draw_rectangle(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        if rect.contains(mouse_x, mouse_y) {
            hover
        } else {
            fill
        },
    );
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        1.0,
        Color::from_rgba(190, 220, 255, 255),
    );
    draw_centered_label(rect.x, rect.y, rect.w, rect.h, label, 18.0, WHITE);
}

fn draw_centered_label(x: f32, y: f32, w: f32, h: f32, label: &str, font_size: f32, color: Color) {
    let dimensions = measure_text(label, None, font_size.round() as u16, 1.0);
    draw_text(
        label,
        x + (w - dimensions.width) * 0.5,
        y + h * 0.5 + dimensions.offset_y - dimensions.height * 0.5,
        font_size,
        color,
    );
}

#[cfg(test)]
mod tests {
    use super::{
        error_jitter, mean_jitter, median_jitter, samples_in_window, sensor_due, weight_alpha,
        ErrorTrace, PoseFormState, Robot,
    };
    use crate::geom::{Angle, Pose};

    #[test]
    fn jitter_is_the_stddev_of_the_error_trace() {
        let errors = [1.0, 3.0, 5.0];
        let jitter = error_jitter(errors.into_iter());
        assert!((jitter - (8.0_f64 / 3.0).sqrt()).abs() < 1e-9);
        assert_eq!(error_jitter(std::iter::empty()), 0.0);
    }

    #[test]
    fn distance_sensors_update_every_33ms_at_100hz() {
        let period = 0.033;
        let dt = 0.01;
        let mut accum = period;
        let mut senses = 0;
        for _ in 0..100 {
            if sensor_due(&mut accum, dt, period) {
                senses += 1;
            }
        }
        assert_eq!(senses, 31);
    }

    #[test]
    fn high_weight_is_more_opaque() {
        assert_eq!(weight_alpha(1.0, 1.0, 1.0), 180);
        assert!(weight_alpha(1.0, 0.0, 1.0) > weight_alpha(0.0, 0.0, 1.0));
        assert_eq!(weight_alpha(1.0, 0.0, 1.0), 255);
        assert_eq!(weight_alpha(0.0, 0.0, 1.0), 28);
    }

    #[test]
    fn mean_and_median_jitter_are_the_error_steps() {
        assert_eq!(mean_jitter(&[]), 0.0);
        assert_eq!(median_jitter(vec![]), 0.0);
        let steps = [1.0, 3.0, 0.0, 5.0];
        assert!((mean_jitter(&steps) - 2.25).abs() < 1e-9);
        assert!((median_jitter(steps.to_vec()) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn playback_window_is_the_last_minute_of_the_route() {
        let route = [
            (0.0, 1.0),
            (30.0, 2.0),
            (50.0, 3.0),
            (70.0, 4.0),
            (100.0, 5.0),
        ];
        let window = samples_in_window(&route, 100.0);
        assert_eq!(window, vec![(50.0, 3.0), (70.0, 4.0), (100.0, 5.0)]);
        assert_eq!(samples_in_window(&route, 20.0), vec![(0.0, 1.0)]);
    }

    #[test]
    fn clear_starts_a_new_session() {
        let mut trace = ErrorTrace::new();
        trace.push(4.0);
        trace.push(6.0);
        trace.clear();
        assert!(trace.samples.is_empty());
        assert_eq!(trace.session_count, 0);
        assert_eq!(trace.session_average(), 0.0);
    }

    #[test]
    fn set_pose_reports_kidnap() {
        let mut robot = Robot {
            pose: Pose::new(40.0, 50.0, Angle::from_degrees(10.0)),
        };
        let mut form = PoseFormState::from_pose(robot.pose);
        form.x = "55".into();
        form.y = "62".into();
        form.heading = "90".into();
        form.kidnap = true;

        assert_eq!(form.apply(&mut robot), Some(true));
        assert_eq!(form.x, "55");
        assert_eq!(form.y, "62");
        assert_eq!(form.heading, "90");
        assert_eq!(robot.pose.x, 55.0);
        assert_eq!(robot.pose.y, 62.0);
        assert!((robot.pose.heading.as_degrees() - 90.0).abs() < 1e-9);

        form.x = "70".into();
        form.kidnap = false;
        assert_eq!(form.apply(&mut robot), Some(false));
        assert_eq!(robot.pose.x, 70.0);
    }
}
