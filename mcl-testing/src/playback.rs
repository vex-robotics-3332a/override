//! Replay of a robot telemetry run. One MCL tick per `odometry.txt` row.

use std::path::{Path, PathBuf};

use crate::geom::{Angle, Pose};
use crate::mcl::{Lidar, MCL};
use crate::sensors::{logged_distance_inches, robot_sensors, DISTANCE_OFFSETS_IN};

#[derive(Clone, Copy, Debug)]
pub struct OdometryRow {
    pub time_ms: f64,
    pub dx: f64,
    pub dy: f64,
    pub heading_deg: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct SensorRow {
    pub time_ms: f64,
    pub values: [Option<f64>; 4],
}

#[derive(Clone, Debug)]
pub struct TelemetryLog {
    pub odometry: Vec<OdometryRow>,
    pub distances: Vec<SensorRow>,
    pub sizes: Vec<SensorRow>,
}

pub fn default_log_dir() -> PathBuf {
    PathBuf::from("/Volumes/ROBOT_SD")
}

pub fn load_default() -> Result<TelemetryLog, String> {
    load_dir(&default_log_dir())
}

pub fn load_dir(dir: &Path) -> Result<TelemetryLog, String> {
    let odometry = read_csv(dir, "odometry.txt")?;
    let distances = read_csv(dir, "distance_readings.txt")?;
    let sizes = read_csv(dir, "size_readings.txt")?;
    Ok(TelemetryLog {
        odometry: parse_odometry(&odometry)?,
        distances: parse_sensor_rows(&distances, true)?,
        sizes: parse_sensor_rows(&sizes, false)?,
    })
}

fn read_csv(dir: &Path, name: &str) -> Result<String, String> {
    let path = dir.join(name);
    std::fs::read_to_string(&path).map_err(|err| format!("{}: {err}", path.display()))
}

pub fn parse_odometry(text: &str) -> Result<Vec<OdometryRow>, String> {
    let mut rows = Vec::new();
    for (line_number, line) in data_lines(text) {
        let fields = split_csv(line);
        if fields.len() < 4 {
            return Err(format!(
                "odometry.txt line {line_number}: need time,dx,dy,heading"
            ));
        }
        rows.push(OdometryRow {
            time_ms: parse_field("odometry.txt", line_number, "time", &fields[0])?,
            dx: parse_field("odometry.txt", line_number, "dx", &fields[1])?,
            dy: parse_field("odometry.txt", line_number, "dy", &fields[2])?,
            heading_deg: parse_field("odometry.txt", line_number, "heading", &fields[3])?,
        });
    }
    Ok(rows)
}

/// `distance` rows treat `0` and below as no reading. Size rows only treat negatives as missing.
pub fn parse_sensor_rows(text: &str, distance: bool) -> Result<Vec<SensorRow>, String> {
    let file = if distance {
        "distance_readings.txt"
    } else {
        "size_readings.txt"
    };
    let mut rows = Vec::new();
    for (line_number, line) in data_lines(text) {
        let fields = split_csv(line);
        if fields.len() < 5 {
            return Err(format!(
                "{file} line {line_number}: need time,left,front,right,back"
            ));
        }
        let mut values = [None; 4];
        for (index, field) in fields[1..5].iter().enumerate() {
            let value = parse_field(file, line_number, "reading", field)?;
            values[index] = if distance {
                (value > 0.0).then_some(value)
            } else {
                (value >= 0.0).then_some(value)
            };
        }
        rows.push(SensorRow {
            time_ms: parse_field(file, line_number, "time", &fields[0])?,
            values,
        });
    }
    Ok(rows)
}

fn data_lines(text: &str) -> Vec<(usize, &str)> {
    text.lines()
        .enumerate()
        .filter_map(|(index, line)| {
            let line = line.trim();
            if line.is_empty() {
                return None;
            }
            let first = line.split(',').next().unwrap_or("").trim();
            if first.parse::<f64>().is_err() {
                return None;
            }
            Some((index + 1, line))
        })
        .collect()
}

fn split_csv(line: &str) -> Vec<&str> {
    line.split(',').map(str::trim).collect()
}

fn parse_field(file: &str, line: usize, name: &str, field: &str) -> Result<f64, String> {
    field
        .parse()
        .map_err(|_| format!("{file} line {line}: {name} is not a number"))
}

/// Closest row in time. An equal distance picks the earlier row.
pub fn nearest(rows: &[SensorRow], time_ms: f64) -> Option<&SensorRow> {
    rows.iter().min_by(|a, b| {
        let da = (a.time_ms - time_ms).abs();
        let db = (b.time_ms - time_ms).abs();
        da.partial_cmp(&db)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                a.time_ms
                    .partial_cmp(&b.time_ms)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    })
}

struct Snap<const N: usize> {
    covered_ms: f64,
    cursor: usize,
    pose: Pose,
    filter: crate::mcl::FilterSnapshot<N>,
}

pub struct PlaybackSession<const N: usize> {
    pub log: TelemetryLog,
    pub cursor: usize,
    pub clock_ms: f64,
    pub pose: Pose,
    pub filter: MCL<N>,
    pub noise: f64,
    /// Inches added after `mm / 25.4`. Left, front, right, back.
    pub distance_offsets: [f64; 4],
    /// Log time in seconds and xy error, one sample per odometry row. Kept for the whole run.
    pub route: Vec<(f64, f64)>,
    snapshots: Vec<Snap<N>>,
}

impl<const N: usize> PlaybackSession<N> {
    pub fn start(log: TelemetryLog, start: Pose, noise: f64) -> Self {
        let mut session = Self {
            log,
            cursor: 0,
            clock_ms: 0.0,
            pose: start,
            filter: fresh_filter(start, noise),
            noise,
            distance_offsets: DISTANCE_OFFSETS_IN,
            route: Vec::new(),
            snapshots: Vec::new(),
        };
        session.push_snapshot(0.0);
        session
    }

    pub fn restart(&mut self, start: Pose) {
        self.cursor = 0;
        self.clock_ms = 0.0;
        self.pose = start;
        self.filter = fresh_filter(start, self.noise);
        self.route.clear();
        self.snapshots.clear();
        self.push_snapshot(0.0);
    }

    pub fn duration_ms(&self) -> f64 {
        self.log
            .odometry
            .last()
            .map(|row| row.time_ms)
            .unwrap_or(0.0)
    }

    pub fn finished(&self) -> bool {
        self.cursor >= self.log.odometry.len()
    }

    /// Milliseconds of log time until the next odometry row.
    pub fn wait_ms(&self) -> f64 {
        let Some(row) = self.log.odometry.get(self.cursor) else {
            return f64::INFINITY;
        };
        (row.time_ms - self.clock_ms).max(0.0)
    }

    pub fn step(&mut self) -> bool {
        let Some(row) = self.log.odometry.get(self.cursor).copied() else {
            return false;
        };
        self.write_sensor_sample(row.time_ms);
        self.pose.x += row.dx;
        self.pose.y += row.dy;
        self.pose.heading = Angle::from_degrees(row.heading_deg);
        self.filter.set_true_pose(self.pose);
        self.filter.lidar.hold_readings = true;
        self.filter
            .tick(Pose::new(row.dx, row.dy, Angle::ZERO), self.pose.heading);
        self.cursor += 1;
        self.clock_ms = row.time_ms;
        self.record_error();
        self.maybe_snapshot(row.time_ms);
        true
    }

    pub fn seek(&mut self, target_ms: f64) {
        let target_ms = target_ms.clamp(0.0, self.duration_ms());
        let index = self
            .snapshots
            .iter()
            .rposition(|snap| snap.covered_ms <= target_ms)
            .unwrap_or(0);
        let snap = self.snapshots[index].clone();
        if self.route.len() < snap.cursor {
            let start = self.snapshots[0].clone();
            self.restore_snap(&start);
        } else {
            self.restore_snap(&snap);
        }
        while self.cursor < self.log.odometry.len()
            && self.log.odometry[self.cursor].time_ms <= target_ms
        {
            if !self.step() {
                break;
            }
        }
        self.clock_ms = target_ms;
    }

    fn restore_snap(&mut self, snap: &Snap<N>) {
        self.cursor = snap.cursor;
        self.pose = snap.pose;
        self.filter.restore(&snap.filter);
        self.clock_ms = snap.covered_ms;
    }

    fn record_error(&mut self) {
        let index = self.cursor - 1;
        if index < self.route.len() {
            return;
        }
        let dx = self.pose.x - self.filter.average_pose.x;
        let dy = self.pose.y - self.filter.average_pose.y;
        self.route
            .push((self.clock_ms / 1000.0, (dx * dx + dy * dy).sqrt()));
    }

    /// Reapply the logged sample from the last consumed odometry row.
    /// Offset edits update the beams without stepping the filter.
    pub fn rewrite_latched_distances(&mut self) {
        let Some(time_ms) = self.last_sample_ms() else {
            return;
        };
        self.write_sensor_sample(time_ms);
    }

    fn last_sample_ms(&self) -> Option<f64> {
        if self.cursor == 0 {
            None
        } else {
            self.log
                .odometry
                .get(self.cursor - 1)
                .map(|row| row.time_ms)
        }
    }

    fn write_sensor_sample(&mut self, time_ms: f64) {
        let distances = nearest(&self.log.distances, time_ms).map(|row| row.values);
        let sizes = nearest(&self.log.sizes, time_ms).map(|row| row.values);
        let offsets = self.distance_offsets;
        for (index, sensor) in self.filter.lidar.sensors.iter_mut().enumerate() {
            // distance_readings.txt is raw millimeters. The brain adds the offset
            // when it reads the sensor (`mm / 25.4 + distance_offset`).
            let inches = distances
                .and_then(|values| values[index])
                .map(|mm| logged_distance_inches(mm, offsets[index]));
            sensor.distance = inches;
            sensor.ray_length = inches;
            sensor.size = sizes.and_then(|values| values[index]);
        }
    }

    fn maybe_snapshot(&mut self, time_ms: f64) {
        let second = (time_ms / 1000.0).floor();
        let last_second = self
            .snapshots
            .last()
            .map(|snap| (snap.covered_ms / 1000.0).floor())
            .unwrap_or(-1.0);
        if second >= 1.0 && second > last_second {
            self.push_snapshot(time_ms);
        }
    }

    fn push_snapshot(&mut self, covered_ms: f64) {
        self.snapshots.push(Snap {
            covered_ms,
            cursor: self.cursor,
            pose: self.pose,
            filter: self.filter.save(),
        });
    }
}

fn fresh_filter<const N: usize>(start: Pose, noise: f64) -> MCL<N> {
    let mut filter = MCL::new(Lidar::new(robot_sensors()), noise);
    filter.initialize(start);
    filter.lidar.hold_readings = true;
    filter.set_true_pose(start);
    filter.lidar.update_offsets(start.heading);
    filter
}

impl<const N: usize> Clone for Snap<N> {
    fn clone(&self) -> Self {
        Self {
            covered_ms: self.covered_ms,
            cursor: self.cursor,
            pose: self.pose,
            filter: self.filter.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensors::size_is_wall;

    #[test]
    fn invalid_sensor_samples_become_none() {
        let distances =
            parse_sensor_rows("time,left,front,right,back\n10,0,-1,254,25.4\n", true).unwrap();
        assert_eq!(distances[0].values, [None, None, Some(254.0), Some(25.4)]);

        let sizes =
            parse_sensor_rows("time,left,front,right,back\n10,-1,0,105,200\n", false).unwrap();
        assert_eq!(sizes[0].values, [None, Some(0.0), Some(105.0), Some(200.0)]);
        assert!(!size_is_wall(sizes[0].values[1]));
        assert!(size_is_wall(sizes[0].values[2]));
        assert!(!size_is_wall(sizes[0].values[3]));
    }

    #[test]
    fn nearest_breaks_ties_toward_the_earlier_row() {
        let rows = parse_sensor_rows("time,left,front,right,back\n10,1,0,0,0\n30,3,0,0,0\n", true)
            .unwrap();
        assert_eq!(nearest(&rows, 10.0).unwrap().time_ms, 10.0);
        assert_eq!(nearest(&rows, 20.0).unwrap().time_ms, 10.0);
        assert_eq!(nearest(&rows, 21.0).unwrap().time_ms, 30.0);
    }

    #[test]
    fn playback_steps_on_odometry_and_uses_the_nearest_reading() {
        let log = TelemetryLog {
            odometry: vec![
                OdometryRow {
                    time_ms: 10.0,
                    dx: 1.0,
                    dy: 2.0,
                    heading_deg: 90.0,
                },
                OdometryRow {
                    time_ms: 1010.0,
                    dx: -0.5,
                    dy: 0.0,
                    heading_deg: 0.0,
                },
            ],
            distances: parse_sensor_rows(
                "time,left,front,right,back\n0,25.4,0,0,0\n40,50.8,0,0,0\n",
                true,
            )
            .unwrap(),
            sizes: parse_sensor_rows(
                "time,left,front,right,back\n0,105,0,0,0\n40,10,0,0,0\n",
                false,
            )
            .unwrap(),
        };
        let start = Pose::new(10.0, 20.0, Angle::ZERO);
        let mut session = PlaybackSession::<8>::start(log, start, 0.0);
        assert!(session.step());
        assert!((session.pose.x - 11.0).abs() < 1e-9);
        assert!((session.pose.y - 22.0).abs() < 1e-9);
        assert!((session.pose.heading.as_degrees() - 90.0).abs() < 1e-9);
        // 25.4 mm is 1 inch, plus the left sensor's +0.5" offset.
        assert!((session.filter.lidar.sensors[0].distance.unwrap() - 1.5).abs() < 1e-9);
        assert_eq!(session.filter.lidar.sensors[0].size, Some(105.0));

        session.seek(1010.0);
        assert!((session.pose.x - 10.5).abs() < 1e-9);
        assert!((session.pose.y - 22.0).abs() < 1e-9);
        assert_eq!(session.filter.lidar.sensors[0].size, Some(10.0));

        assert_eq!(session.route.len(), 2);
        assert!((session.route[0].0 - 0.01).abs() < 1e-9);
        assert!((session.route[1].0 - 1.01).abs() < 1e-9);

        session.seek(0.0);
        assert!((session.pose.x - 10.0).abs() < 1e-9);
        assert!((session.pose.y - 20.0).abs() < 1e-9);
        assert_eq!(session.cursor, 0);
        assert_eq!(session.route.len(), 2);
    }

    #[test]
    fn playback_keeps_the_route_past_one_minute() {
        let log = TelemetryLog {
            odometry: vec![
                OdometryRow {
                    time_ms: 10.0,
                    dx: 1.0,
                    dy: 0.0,
                    heading_deg: 0.0,
                },
                OdometryRow {
                    time_ms: 70_000.0,
                    dx: 1.0,
                    dy: 0.0,
                    heading_deg: 0.0,
                },
            ],
            distances: Vec::new(),
            sizes: Vec::new(),
        };
        let mut session = PlaybackSession::<4>::start(log, Pose::new(0.0, 0.0, Angle::ZERO), 0.0);
        assert!(session.step());
        assert!(session.step());
        assert_eq!(session.route.len(), 2);
        assert!(session.route[1].0 > 60.0);

        session.seek(10.0);
        assert_eq!(session.cursor, 1);
        assert_eq!(session.route.len(), 2);
        assert!(session.route[1].0 > 60.0);

        session.seek(70_000.0);
        assert_eq!(session.route.len(), 2);
        assert!(session.route[1].0 > 60.0);
    }

    #[test]
    fn playback_adds_each_sensors_distance_offset() {
        let log = TelemetryLog {
            odometry: vec![OdometryRow {
                time_ms: 10.0,
                dx: 0.0,
                dy: 0.0,
                heading_deg: 0.0,
            }],
            distances: parse_sensor_rows("time,left,front,right,back\n10,254,254,254,254\n", true)
                .unwrap(),
            sizes: Vec::new(),
        };
        let mut session = PlaybackSession::<4>::start(log, Pose::new(0.0, 0.0, Angle::ZERO), 0.0);
        assert!(session.step());
        let got: Vec<f64> = session
            .filter
            .lidar
            .sensors
            .iter()
            .map(|sensor| sensor.distance.unwrap())
            .collect();
        let expect = [10.5, 9.75, 10.4, 9.75];
        for (index, (got, expect)) in got.iter().zip(expect).enumerate() {
            assert!(
                (got - expect).abs() < 1e-9,
                "sensor {index}: {got} != {expect}"
            );
        }

        session.distance_offsets[0] = 1.25;
        session.rewrite_latched_distances();
        assert!((session.filter.lidar.sensors[0].distance.unwrap() - 11.25).abs() < 1e-9);
    }
}
