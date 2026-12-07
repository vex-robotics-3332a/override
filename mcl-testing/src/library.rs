//! Named playbacks saved next to the crate. Each one keeps the start pose it was saved with.

use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::json;

use crate::geom::{Angle, Pose};
use crate::playback::{OdometryRow, SensorRow, TelemetryLog};

#[derive(Clone, Debug)]
pub struct SavedPlayback {
    pub id: String,
    pub name: String,
    pub start: Pose,
    /// Unix seconds when the playback was saved.
    pub created: i64,
}

pub fn list() -> Vec<SavedPlayback> {
    list_in(&root())
}

pub fn save(name: &str, log: &TelemetryLog, start: Pose) -> Result<SavedPlayback, String> {
    save_in(&root(), name, log, start)
}

pub fn load(id: &str) -> Result<(TelemetryLog, Pose), String> {
    load_in(&root(), id)
}

pub fn delete(id: &str) -> Result<(), String> {
    delete_in(&root(), id)
}

pub fn rename(id: &str, name: &str) -> Result<String, String> {
    rename_in(&root(), id, name)
}

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("playbacks")
}

pub fn list_in(root: &Path) -> Vec<SavedPlayback> {
    let mut saved = Vec::new();
    let Ok(entries) = std::fs::read_dir(root) else {
        return saved;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_dir() {
            continue;
        }
        let Some(id) = path.file_name().and_then(|name| name.to_str()) else {
            continue;
        };
        if let Some(item) = read_meta(&path, id) {
            saved.push(item);
        }
    }
    saved.sort_by(|a, b| {
        b.created
            .cmp(&a.created)
            .then_with(|| a.name.to_lowercase().cmp(&b.name.to_lowercase()))
    });
    saved
}

pub fn save_in(
    root: &Path,
    name: &str,
    log: &TelemetryLog,
    start: Pose,
) -> Result<SavedPlayback, String> {
    let trimmed = name.trim();
    let name = if trimmed.is_empty() {
        "playback"
    } else {
        trimmed
    };
    let id = unique_id(root, name);
    let dir = root.join(&id);
    std::fs::create_dir_all(&dir).map_err(|err| format!("could not create {id}: {err}"))?;
    write_log(&dir, log)?;
    let created = unix_now();
    write_meta(&dir, name, start, created)?;
    Ok(SavedPlayback {
        id,
        name: name.to_string(),
        start,
        created,
    })
}

pub fn load_in(root: &Path, id: &str) -> Result<(TelemetryLog, Pose), String> {
    let dir = root.join(id);
    let item = read_meta(&dir, id).ok_or_else(|| format!("no saved playback {id}"))?;
    let log = crate::playback::load_dir(&dir)?;
    Ok((log, item.start))
}

pub fn rename_in(root: &Path, id: &str, name: &str) -> Result<String, String> {
    let name = name.trim();
    if name.is_empty() {
        return Err("type a name first".to_string());
    }
    let dir = root.join(id);
    let item = read_meta(&dir, id).ok_or_else(|| format!("no saved playback {id}"))?;
    write_meta(&dir, name, item.start, item.created)?;
    Ok(name.to_string())
}

pub fn delete_in(root: &Path, id: &str) -> Result<(), String> {
    let dir = root.join(id);
    if !dir.is_dir() {
        return Err(format!("no saved playback {id}"));
    }
    std::fs::remove_dir_all(&dir).map_err(|err| format!("could not delete {id}: {err}"))
}

fn read_meta(dir: &Path, id: &str) -> Option<SavedPlayback> {
    let text = std::fs::read_to_string(dir.join("meta.json")).ok()?;
    let value: serde_json::Value = serde_json::from_str(&text).ok()?;
    let name = value.get("name")?.as_str()?.to_string();
    let start = value.get("start")?;
    let x = start.get("x")?.as_f64()?;
    let y = start.get("y")?.as_f64()?;
    let heading = start.get("heading")?.as_f64()?;
    let pose = Pose::new(x, y, Angle::from_degrees(heading));
    let created = match value.get("created").and_then(|stamp| stamp.as_i64()) {
        Some(created) => created,
        None => {
            let created = dir_mtime(dir);
            let _ = write_meta(dir, &name, pose, created);
            created
        }
    };
    Some(SavedPlayback {
        id: id.to_string(),
        name,
        start: pose,
        created,
    })
}

fn write_meta(dir: &Path, name: &str, start: Pose, created: i64) -> Result<(), String> {
    let meta = json!({
        "name": name,
        "created": created,
        "start": {
            "x": start.x,
            "y": start.y,
            "heading": start.heading.as_degrees(),
        },
    });
    let text = serde_json::to_string_pretty(&meta).unwrap_or_else(|_| "{}".to_string());
    std::fs::write(dir.join("meta.json"), format!("{text}\n"))
        .map_err(|err| format!("could not write meta: {err}"))
}

fn unix_now() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_secs() as i64)
        .unwrap_or(0)
}

fn dir_mtime(dir: &Path) -> i64 {
    std::fs::metadata(dir)
        .and_then(|meta| meta.modified())
        .ok()
        .and_then(|time| time.duration_since(UNIX_EPOCH).ok())
        .map(|duration| duration.as_secs() as i64)
        .unwrap_or_else(unix_now)
}

/// Local time, `Dec 06, 2026  00:26`.
pub fn format_created(unix: i64) -> String {
    let clock = unix as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    let ok = unsafe { libc::localtime_r(&clock, &mut tm) };
    if ok.is_null() {
        return unix.to_string();
    }
    let mut buf = [0u8; 64];
    let written = unsafe {
        libc::strftime(
            buf.as_mut_ptr() as *mut libc::c_char,
            buf.len(),
            b"%b %d, %Y  %H:%M\0".as_ptr() as *const libc::c_char,
            &tm,
        )
    };
    if written == 0 {
        return unix.to_string();
    }
    String::from_utf8_lossy(&buf[..written]).into_owned()
}

fn unique_id(root: &Path, name: &str) -> String {
    let base = slug(name);
    if !root.join(&base).exists() {
        return base;
    }
    let mut n = 2;
    loop {
        let id = format!("{base}-{n}");
        if !root.join(&id).exists() {
            return id;
        }
        n += 1;
    }
}

fn slug(name: &str) -> String {
    let mut out = String::new();
    for ch in name.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
        } else if (ch == ' ' || ch == '-' || ch == '_') && !out.ends_with('-') {
            out.push('-');
        }
    }
    let out = out.trim_matches('-').to_string();
    if out.is_empty() {
        "playback".to_string()
    } else {
        out
    }
}

fn write_log(dir: &Path, log: &TelemetryLog) -> Result<(), String> {
    write_odometry(&dir.join("odometry.txt"), &log.odometry)?;
    write_sensors(&dir.join("distance_readings.txt"), &log.distances, true)?;
    write_sensors(&dir.join("size_readings.txt"), &log.sizes, false)?;
    Ok(())
}

fn write_odometry(path: &Path, rows: &[OdometryRow]) -> Result<(), String> {
    let mut text = String::from("time,dx,dy,heading\n");
    for row in rows {
        text.push_str(&format!(
            "{},{},{},{}\n",
            row.time_ms, row.dx, row.dy, row.heading_deg
        ));
    }
    std::fs::write(path, text).map_err(|err| format!("odometry: {err}"))
}

fn write_sensors(path: &Path, rows: &[SensorRow], distance: bool) -> Result<(), String> {
    let mut text = String::from("time,left,front,right,back\n");
    for row in rows {
        text.push_str(&format!("{}", row.time_ms));
        for value in row.values {
            text.push(',');
            match value {
                Some(value) => text.push_str(&format!("{value}")),
                None => text.push_str(if distance { "-1" } else { "-1" }),
            }
        }
        text.push('\n');
    }
    std::fs::write(path, text).map_err(|err| format!("{}: {err}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn save_load_and_delete_keep_the_start_pose() {
        let root = std::env::temp_dir().join(format!("mcl-playbacks-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let log = TelemetryLog {
            odometry: vec![OdometryRow {
                time_ms: 10.0,
                dx: 1.5,
                dy: -0.25,
                heading_deg: 15.0,
            }],
            distances: vec![SensorRow {
                time_ms: 10.0,
                values: [Some(25.4), None, None, None],
            }],
            sizes: vec![SensorRow {
                time_ms: 10.0,
                values: [Some(105.0), None, None, None],
            }],
        };
        let start = Pose::new(11.5, 46.25, Angle::from_degrees(90.0));
        let saved = save_in(&root, "Skills run", &log, start).unwrap();
        assert_eq!(saved.name, "Skills run");
        let (loaded, pose) = load_in(&root, &saved.id).unwrap();
        assert_eq!(loaded.odometry.len(), 1);
        assert!((loaded.odometry[0].dx - 1.5).abs() < 1e-9);
        assert_eq!(loaded.distances[0].values[0], Some(25.4));
        assert!(loaded.distances[0].values[1].is_none());
        assert!((pose.x - 11.5).abs() < 1e-9);
        assert!((pose.y - 46.25).abs() < 1e-9);
        assert!((pose.heading.as_degrees() - 90.0).abs() < 1e-6);
        assert!((saved.created - unix_now()).abs() < 5);
        let renamed = rename_in(&root, &saved.id, " Skills final ").unwrap();
        assert_eq!(renamed, "Skills final");
        let listed = list_in(&root);
        assert_eq!(listed[0].id, saved.id);
        assert_eq!(listed[0].name, "Skills final");
        assert_eq!(listed[0].created, saved.created);
        assert!((listed[0].start.x - 11.5).abs() < 1e-9);
        assert!(rename_in(&root, &saved.id, "  ").is_err());
        delete_in(&root, &saved.id).unwrap();
        assert!(list_in(&root).is_empty());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn list_is_newest_first_and_stamps_saves_that_have_no_time() {
        let root = std::env::temp_dir().join(format!("mcl-playbacks-order-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        write_meta_file(&root, "older", "Older", Some(1_700_000_000));
        write_meta_file(&root, "fresh", "Fresh", None);
        let listed = list_in(&root);
        assert_eq!(listed.len(), 2);
        assert_eq!(listed[0].id, "fresh");
        assert!(listed[0].created > listed[1].created);
        let stamped = std::fs::read_to_string(root.join("fresh").join("meta.json")).unwrap();
        assert!(stamped.contains("\"created\""));
        let kept = std::fs::read_to_string(root.join("older").join("meta.json")).unwrap();
        assert!(kept.contains("1700000000"));
        let _ = std::fs::remove_dir_all(&root);
    }

    fn write_meta_file(root: &Path, id: &str, name: &str, created: Option<i64>) {
        let dir = root.join(id);
        std::fs::create_dir_all(&dir).unwrap();
        let mut meta = json!({
            "name": name,
            "start": { "x": 1.0, "y": 2.0, "heading": 3.0 },
        });
        if let Some(created) = created {
            meta["created"] = json!(created);
        }
        std::fs::write(
            dir.join("meta.json"),
            serde_json::to_string_pretty(&meta).unwrap(),
        )
        .unwrap();
    }
}
