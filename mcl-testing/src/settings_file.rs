//! `settings.json` next to this crate. Missing keys keep the robot defaults.

use std::path::PathBuf;

use serde_json::{json, Map, Value};

use crate::geom::{Angle, Pose};
use crate::tuning::{knob_at, FieldArt, Tuning, KNOB_COUNT};

pub struct Persisted {
    pub tuning: Tuning,
    pub start: Pose,
    pub kidnap: bool,
    pub image_path: String,
}

pub struct SettingsStore {
    last: String,
}

impl SettingsStore {
    pub fn load() -> (Self, Persisted) {
        let path = path();
        let text = std::fs::read_to_string(&path).unwrap_or_default();
        let persisted = decode(&text);
        let encoded = encode(
            &persisted.tuning,
            persisted.start,
            persisted.kidnap,
            &persisted.image_path,
        );
        if text != encoded && std::fs::write(&path, &encoded).is_err() {
            return (
                Self {
                    last: String::new(),
                },
                persisted,
            );
        }
        (Self { last: encoded }, persisted)
    }

    pub fn store(&mut self, tuning: &Tuning, start: Pose, kidnap: bool, image_path: &str) {
        let encoded = encode(tuning, start, kidnap, image_path);
        if encoded == self.last {
            return;
        }
        if std::fs::write(path(), &encoded).is_ok() {
            self.last = encoded;
        }
    }
}

fn path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("settings.json")
}

fn default_start() -> Pose {
    Pose::new(100.0, 40.0, Angle::from_degrees(20.0))
}

pub fn encode(tuning: &Tuning, start: Pose, kidnap: bool, image_path: &str) -> String {
    let mounts = ["left", "front", "right", "back"];
    let mut mount_map = Map::new();
    for (name, mount) in mounts.iter().zip(tuning.mounts) {
        mount_map.insert(
            (*name).to_string(),
            json!({
                "x": mount.x,
                "y": mount.y,
                "heading": mount.heading.as_degrees(),
            }),
        );
    }
    let value = json!({
        "start_pose": {
            "x": start.x,
            "y": start.y,
            "heading": start.heading.as_degrees(),
        },
        "kidnap": kidnap,
        "xy_noise": tuning.xy_noise,
        "gaussian_factor": tuning.gaussian_factor,
        "gaussian_stdev": tuning.gaussian_stdev,
        "gaussian_floor": tuning.gaussian_floor,
        "wall_lower": tuning.wall_lower,
        "wall_upper": tuning.wall_upper,
        "close_range_mm": tuning.close_range_mm,
        "max_range_mm": tuning.max_range_mm,
        "close_clean_angle_deg": tuning.close_clean_angle_deg,
        "far_clean_angle_deg": tuning.far_clean_angle_deg,
        "close_flicker_width_deg": tuning.close_flicker_width_deg,
        "far_outer_angle_deg": tuning.far_outer_angle_deg,
        "flicker_noise_mm": tuning.flicker_noise_mm,
        "base_noise_mm": tuning.base_noise_mm,
        "flicker_invalid_probability": tuning.flicker_invalid_probability,
        "distance_offsets": {
            "left": tuning.distance_offsets[0],
            "front": tuning.distance_offsets[1],
            "right": tuning.distance_offsets[2],
            "back": tuning.distance_offsets[3],
        },
        "mounts": mount_map,
        "linear_speed": tuning.linear_speed,
        "turn_speed_deg": tuning.turn_speed_deg,
        "sensor_period_ms": tuning.sensor_period_ms,
        "field_opacity": tuning.field_opacity as f64,
        "field": match tuning.field {
            FieldArt::Match => "match",
            FieldArt::Skills => "skills",
        },
        "body_length": tuning.body_length,
        "body_width": tuning.body_width,
        "tracking_forward": tuning.tracking_forward,
        "robot_image": image_path,
        "image_width": tuning.image_width,
        "image_offset_x": tuning.image_offset_x,
        "image_offset_y": tuning.image_offset_y,
        "image_rotation": tuning.image_rotation,
        "image_opacity": tuning.image_opacity as f64,
        "show_odom": tuning.show_odom,
        "show_mcl": tuning.show_mcl,
    });
    let mut text = serde_json::to_string_pretty(&value).unwrap_or_else(|_| "{}".to_string());
    text.push('\n');
    text
}

pub fn decode(text: &str) -> Persisted {
    let mut tuning = Tuning::robot();
    let mut start = default_start();
    let mut kidnap = true;
    let mut image_path = String::new();
    if let Ok(value) = serde_json::from_str::<Value>(text) {
        if let Some(map) = value.as_object() {
            overlay(&mut tuning, &mut start, &mut kidnap, &mut image_path, map);
        }
    }
    for index in 0..KNOB_COUNT {
        let knob = knob_at(index);
        tuning.set(knob, tuning.get(knob));
    }
    tuning.field_opacity = tuning.field_opacity.clamp(0.0, 1.0);
    Persisted {
        tuning,
        start,
        kidnap,
        image_path,
    }
}

fn overlay(
    tuning: &mut Tuning,
    start: &mut Pose,
    kidnap: &mut bool,
    image_path: &mut String,
    map: &Map<String, Value>,
) {
    set_f64(map, "xy_noise", &mut tuning.xy_noise);
    set_f64(map, "gaussian_factor", &mut tuning.gaussian_factor);
    set_f64(map, "gaussian_stdev", &mut tuning.gaussian_stdev);
    set_f64(map, "gaussian_floor", &mut tuning.gaussian_floor);
    set_f64(map, "wall_lower", &mut tuning.wall_lower);
    set_f64(map, "wall_upper", &mut tuning.wall_upper);
    set_f64(map, "close_range_mm", &mut tuning.close_range_mm);
    set_f64(map, "max_range_mm", &mut tuning.max_range_mm);
    set_f64(
        map,
        "close_clean_angle_deg",
        &mut tuning.close_clean_angle_deg,
    );
    set_f64(map, "far_clean_angle_deg", &mut tuning.far_clean_angle_deg);
    set_f64(
        map,
        "close_flicker_width_deg",
        &mut tuning.close_flicker_width_deg,
    );
    set_f64(map, "far_outer_angle_deg", &mut tuning.far_outer_angle_deg);
    set_f64(map, "flicker_noise_mm", &mut tuning.flicker_noise_mm);
    set_f64(map, "base_noise_mm", &mut tuning.base_noise_mm);
    set_f64(
        map,
        "flicker_invalid_probability",
        &mut tuning.flicker_invalid_probability,
    );
    set_f64(map, "body_length", &mut tuning.body_length);
    set_f64(map, "body_width", &mut tuning.body_width);
    set_f64(map, "tracking_forward", &mut tuning.tracking_forward);
    set_f64(map, "image_width", &mut tuning.image_width);
    set_f64(map, "image_offset_x", &mut tuning.image_offset_x);
    set_f64(map, "image_offset_y", &mut tuning.image_offset_y);
    set_f64(map, "image_rotation", &mut tuning.image_rotation);
    if let Some(opacity) = map.get("image_opacity").and_then(Value::as_f64) {
        if opacity.is_finite() {
            tuning.image_opacity = opacity.clamp(0.0, 1.0) as f32;
        }
    }
    if let Some(flag) = map.get("show_odom").and_then(Value::as_bool) {
        tuning.show_odom = flag;
    }
    if let Some(flag) = map.get("show_mcl").and_then(Value::as_bool) {
        tuning.show_mcl = flag;
    }
    if let Some(path) = map.get("robot_image").and_then(Value::as_str) {
        *image_path = path.to_string();
    }
    set_f64(map, "linear_speed", &mut tuning.linear_speed);
    set_f64(map, "turn_speed_deg", &mut tuning.turn_speed_deg);
    set_f64(map, "sensor_period_ms", &mut tuning.sensor_period_ms);
    if let Some(opacity) = map.get("field_opacity").and_then(Value::as_f64) {
        if opacity.is_finite() {
            tuning.field_opacity = opacity.clamp(0.0, 1.0) as f32;
        }
    }
    if let Some(name) = map.get("field").and_then(Value::as_str) {
        tuning.field = match name.to_ascii_lowercase().as_str() {
            "skills" => FieldArt::Skills,
            "match" => FieldArt::Match,
            _ => tuning.field,
        };
    }
    if let Some(flag) = map.get("kidnap").and_then(Value::as_bool) {
        *kidnap = flag;
    }
    if let Some(pose) = map.get("start_pose").and_then(Value::as_object) {
        if let Some(x) = finite(pose, "x") {
            start.x = x;
        }
        if let Some(y) = finite(pose, "y") {
            start.y = y;
        }
        if let Some(heading) = finite(pose, "heading") {
            start.heading = Angle::from_degrees(heading);
        }
    }
    if let Some(offsets) = map.get("distance_offsets").and_then(Value::as_object) {
        let names = ["left", "front", "right", "back"];
        for (index, name) in names.iter().enumerate() {
            if let Some(value) = finite(offsets, name) {
                tuning.distance_offsets[index] = value;
            }
        }
    }
    if let Some(mounts) = map.get("mounts").and_then(Value::as_object) {
        let names = ["left", "front", "right", "back"];
        for (index, name) in names.iter().enumerate() {
            let Some(mount) = mounts.get(*name).and_then(Value::as_object) else {
                continue;
            };
            if let Some(x) = finite(mount, "x") {
                tuning.mounts[index].x = x;
            }
            if let Some(y) = finite(mount, "y") {
                tuning.mounts[index].y = y;
            }
            if let Some(heading) = finite(mount, "heading") {
                tuning.mounts[index].heading = Angle::from_degrees(heading);
            }
        }
    }
}

fn set_f64(map: &Map<String, Value>, key: &str, slot: &mut f64) {
    if let Some(value) = finite(map, key) {
        *slot = value;
    }
}

fn finite(map: &Map<String, Value>, key: &str) -> Option<f64> {
    let value = map.get(key)?.as_f64()?;
    value.is_finite().then_some(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_keeps_pose_and_changed_constants() {
        let mut tuning = Tuning::robot();
        tuning.xy_noise = 0.2;
        tuning.field_opacity = 0.35;
        tuning.field = FieldArt::Skills;
        tuning.distance_offsets[2] = 1.25;
        tuning.mounts[1].x = 3.5;
        let start = Pose::new(12.0, 34.5, Angle::from_degrees(-15.0));
        let loaded = decode(&encode(&tuning, start, false, "robot.png"));
        assert_eq!(loaded.image_path, "robot.png");
        assert!((loaded.tuning.xy_noise - 0.2).abs() < 1e-9);
        assert!((loaded.tuning.gaussian_stdev - 2.5).abs() < 1e-9);
        assert!((loaded.tuning.field_opacity - 0.35).abs() < 1e-5);
        assert_eq!(loaded.tuning.field, FieldArt::Skills);
        assert!((loaded.tuning.distance_offsets[2] - 1.25).abs() < 1e-9);
        assert!((loaded.tuning.mounts[1].x - 3.5).abs() < 1e-9);
        assert!((loaded.start.x - 12.0).abs() < 1e-9);
        assert!((loaded.start.y - 34.5).abs() < 1e-9);
        assert!((loaded.start.heading.as_degrees() + 15.0).abs() < 1e-9);
        assert!(!loaded.kidnap);
    }

    #[test]
    fn missing_keys_keep_the_robot_defaults() {
        let loaded = decode(r#"{"xy_noise": 0.5, "start_pose": {"x": 8}}"#);
        assert!((loaded.tuning.xy_noise - 0.5).abs() < 1e-9);
        assert!((loaded.tuning.gaussian_stdev - 2.5).abs() < 1e-9);
        assert!((loaded.tuning.sensor_period_ms - 33.0).abs() < 1e-9);
        assert!((loaded.tuning.distance_offsets[0] - 0.5).abs() < 1e-9);
        assert!((loaded.start.x - 8.0).abs() < 1e-9);
        assert!((loaded.start.y - 40.0).abs() < 1e-9);
        assert!((loaded.start.heading.as_degrees() - 20.0).abs() < 1e-9);
        assert!(loaded.kidnap);
        assert!((loaded.tuning.body_length - 15.5).abs() < 1e-9);
        assert!(loaded.image_path.is_empty());
    }

    #[test]
    fn corrupt_file_keeps_the_defaults() {
        let loaded = decode("not json");
        let robot = Tuning::robot();
        assert!((loaded.tuning.xy_noise - robot.xy_noise).abs() < 1e-9);
        assert!((loaded.start.x - 100.0).abs() < 1e-9);
        assert!((loaded.start.y - 40.0).abs() < 1e-9);
        assert!((loaded.start.heading.as_degrees() - 20.0).abs() < 1e-9);
    }
}
