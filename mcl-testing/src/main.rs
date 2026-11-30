mod geom;
mod mcl;
mod sensors;

use geom::{Angle, CartesianVector, Pose, FIELD_HEIGHT, FIELD_WIDTH};
use macroquad::prelude::*;
use mcl::{Lidar, MCL};
use sensors::{robot_sensors, FieldRect};

const PARTICLES: usize = 10000;
const XY_NOISE: f64 = 0.2;
const TICK_HZ: f64 = 100.0;
const LINEAR_SPEED: f64 = 40.0;
const TURN_SPEED_DEG: f64 = 90.0;

/// 15.5" front-to-back, 13.5" across the front. The tracking center (pose origin
/// and sensor-offset origin) is 2" forward of the geometric center. +x is 0°.
const BODY_LENGTH: f64 = 15.5;
const BODY_WIDTH: f64 = 13.5;
const TRACKING_FORWARD: f64 = 2.0;
const BODY_MIN_X: f64 = -TRACKING_FORWARD - BODY_LENGTH / 2.0;
const BODY_MAX_X: f64 = -TRACKING_FORWARD + BODY_LENGTH / 2.0;
const BODY_MIN_Y: f64 = -BODY_WIDTH / 2.0;
const BODY_MAX_Y: f64 = BODY_WIDTH / 2.0;
/// Keeps the rotated chassis inside the field. Rear corner is about 11.9" out.
const FIELD_INSET: f64 = 12.0;

const HUD_HEIGHT: f32 = 96.0;
const MARGIN: f32 = 20.0;

struct Robot {
    pose: Pose,
}

struct View {
    origin_x: f32,
    origin_y: f32,
    scale: f32,
}

impl View {
    fn fit() -> Self {
        let avail_w = screen_width() - MARGIN * 2.0;
        let avail_h = screen_height() - HUD_HEIGHT - MARGIN;
        let scale = (avail_w / FIELD_WIDTH as f32).min(avail_h / FIELD_HEIGHT as f32);
        let field_px = FIELD_WIDTH as f32 * scale;
        let extra = (screen_height() - HUD_HEIGHT - field_px).max(0.0);
        Self {
            origin_x: (screen_width() - field_px) * 0.5,
            origin_y: HUD_HEIGHT + extra * 0.5 + field_px,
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
        window_width: 980,
        window_height: 1040,
        high_dpi: true,
        ..Default::default()
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let mut robot = Robot {
        pose: Pose::new(100.0, 40.0, Angle::from_degrees(20.0)),
    };
    let mut filter = MCL::<PARTICLES>::new(Lidar::new(robot_sensors()), XY_NOISE);
    filter.scatter_uniform(robot.pose.heading);

    let mut tick_accum = 0.0;
    let tick_period = 1.0 / TICK_HZ;
    let mut obstacles: Vec<FieldRect> = Vec::new();
    let mut drag_start: Option<(f64, f64)> = None;

    loop {
        let dt = (get_frame_time() as f64).min(0.1);
        let view = View::fit();

        if is_key_pressed(KeyCode::R) {
            filter.scatter_uniform(robot.pose.heading);
        }
        if is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete) {
            obstacles.pop();
        }

        let (mouse_x, mouse_y) = mouse_position();
        let cursor = clamp_to_field(view.unmap(mouse_x, mouse_y));
        if is_mouse_button_pressed(MouseButton::Left) && on_field(view.unmap(mouse_x, mouse_y)) {
            drag_start = Some(cursor);
        }
        let drag_rect = drag_start.map(|start| FieldRect::from_corners(start, cursor));
        if is_mouse_button_released(MouseButton::Left) {
            if let Some(rect) = drag_rect {
                if rect.width() >= 0.5 && rect.height() >= 0.5 {
                    obstacles.push(rect);
                }
            }
            drag_start = None;
        }

        let forward = drive_axis(KeyCode::W, KeyCode::Up, KeyCode::S, KeyCode::Down);
        let turn = drive_axis(KeyCode::A, KeyCode::Left, KeyCode::D, KeyCode::Right);
        tick_accum += dt;
        filter.lidar.obstacles = obstacles.clone();

        while tick_accum >= tick_period {
            let applied = integrate_motion(&mut robot, forward, turn, tick_period);
            filter.set_true_pose(robot.pose);
            filter.tick(
                Pose::new(applied.x, applied.y, Angle::ZERO),
                robot.pose.heading,
            );
            tick_accum -= tick_period;
        }

        filter.set_true_pose(robot.pose);
        filter.lidar.update_distance_readings();
        filter.average_pose.heading = robot.pose.heading;

        draw_frame(&robot, &filter, &view, &obstacles, drag_rect);
        next_frame().await;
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

fn integrate_motion(robot: &mut Robot, forward: f64, turn: f64, dt: f64) -> CartesianVector {
    let d_heading = Angle::from_degrees(turn * TURN_SPEED_DEG * dt);
    let mid_heading = robot.pose.heading + Angle::from_radians(d_heading.as_radians() * 0.5);
    let delta = CartesianVector::new(forward * LINEAR_SPEED * dt, 0.0).rotate(mid_heading);

    let new_x = (robot.pose.x + delta.x).clamp(FIELD_INSET, FIELD_WIDTH - FIELD_INSET);
    let new_y = (robot.pose.y + delta.y).clamp(FIELD_INSET, FIELD_HEIGHT - FIELD_INSET);
    let applied = CartesianVector::new(new_x - robot.pose.x, new_y - robot.pose.y);
    robot.pose.x = new_x;
    robot.pose.y = new_y;
    robot.pose.heading = robot.pose.heading + d_heading;
    applied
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
) {
    clear_background(Color::from_rgba(18, 20, 24, 255));
    draw_field(view);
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
    draw_particles(view, filter);
    draw_robot(
        view,
        robot.pose,
        Color::from_rgba(90, 170, 235, 210),
        Some(Color::from_rgba(70, 150, 220, 160)),
        WHITE,
    );
    draw_robot(
        view,
        filter.average_pose,
        Color::from_rgba(255, 140, 50, 255),
        None,
        Color::from_rgba(255, 170, 80, 255),
    );
    draw_beams(view, filter);
    draw_hud(robot, filter);
}

fn draw_field(view: &View) {
    let origin = view.map(0.0, 0.0);
    let far = view.map(FIELD_WIDTH, FIELD_HEIGHT);
    draw_rectangle(
        origin.x,
        far.y,
        far.x - origin.x,
        origin.y - far.y,
        Color::from_rgba(36, 48, 42, 255),
    );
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

fn draw_particles(view: &View, filter: &MCL<PARTICLES>) {
    let color = Color::from_rgba(255, 214, 80, 210);
    for particle in &filter.particles {
        let point = view.map(particle.x, particle.y);
        draw_circle(point.x, point.y, 2.0, color);
    }
}

fn draw_beams(view: &View, filter: &MCL<PARTICLES>) {
    for (index, sensor) in filter.lidar.sensors.iter().enumerate() {
        let Some((origin, end)) = sensor.beam() else {
            continue;
        };
        let color = beam_color(index);
        let start = view.map(origin.0, origin.1);
        let stop = view.map(end.0, end.1);
        draw_line(start.x, start.y, stop.x, stop.y, 2.0, color);
        draw_circle(start.x, start.y, 3.5, color);
    }
}

/// Left, front, right, back.
fn beam_color(index: usize) -> Color {
    match index {
        0 => Color::from_rgba(80, 220, 140, 255),
        1 => Color::from_rgba(255, 220, 70, 255),
        2 => Color::from_rgba(255, 150, 60, 255),
        _ => Color::from_rgba(230, 90, 130, 255),
    }
}

fn draw_robot(view: &View, pose: Pose, outline: Color, fill: Option<Color>, front: Color) {
    let corners = [
        local_to_world(pose, BODY_MIN_X, BODY_MIN_Y),
        local_to_world(pose, BODY_MAX_X, BODY_MIN_Y),
        local_to_world(pose, BODY_MAX_X, BODY_MAX_Y),
        local_to_world(pose, BODY_MIN_X, BODY_MAX_Y),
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

    let mark_base = local_to_world(pose, BODY_MAX_X, 0.0);
    let mark_tip = local_to_world(pose, BODY_MAX_X + 2.5, 0.0);
    let base = view.map(mark_base.0, mark_base.1);
    let tip = view.map(mark_tip.0, mark_tip.1);
    draw_line(base.x, base.y, tip.x, tip.y, 2.0, front);
}

fn local_to_world(pose: Pose, x: f64, y: f64) -> (f64, f64) {
    let offset = CartesianVector::new(x, y).rotate(pose.heading);
    (pose.x + offset.x, pose.y + offset.y)
}

fn draw_hud(robot: &Robot, filter: &MCL<PARTICLES>) {
    let true_pose = format!(
        "True   x={:6.1}   y={:6.1}   h={:6.1} deg",
        robot.pose.x,
        robot.pose.y,
        wrap_degrees(robot.pose.heading)
    );
    let estimate = format!(
        "MCL    x={:6.1}   y={:6.1}   h={:6.1} deg",
        filter.average_pose.x,
        filter.average_pose.y,
        wrap_degrees(filter.average_pose.heading)
    );
    let hits = format!(
        "Sensors {}/4     WASD or arrows drive     R resets particles",
        filter.lidar.hit_count()
    );
    let obstacles = "Drag on the field to add a rectangle     Backspace removes the last one";
    draw_text(
        &true_pose,
        16.0,
        22.0,
        22.0,
        Color::from_rgba(140, 190, 235, 255),
    );
    draw_text(
        &estimate,
        16.0,
        44.0,
        22.0,
        Color::from_rgba(255, 160, 80, 255),
    );
    draw_text(
        &hits,
        16.0,
        66.0,
        20.0,
        Color::from_rgba(190, 190, 190, 255),
    );
    draw_text(
        obstacles,
        16.0,
        88.0,
        20.0,
        Color::from_rgba(190, 190, 190, 255),
    );
}

fn wrap_degrees(angle: Angle) -> f64 {
    let mut degrees = angle.as_degrees() % 360.0;
    if degrees < 0.0 {
        degrees += 360.0;
    }
    degrees
}
