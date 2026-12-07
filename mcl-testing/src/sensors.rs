use crate::geom::{CartesianVector, Heading, Pose, FIELD_HEIGHT, FIELD_WIDTH};
use rand::Rng;

pub const MM_PER_INCH: f64 = 25.4;

/// Distance at and below which the close-range angle limits apply.
pub const CLOSE_RANGE_MM: f64 = 1500.0;
/// Past this distance the sensor returns nothing. At this distance the far-range angles apply.
pub const MAX_RANGE_MM: f64 = 2500.0;
#[allow(dead_code)]
pub const MAX_RANGE_INCHES: f64 = MAX_RANGE_MM / MM_PER_INCH;

/// Incidence angle from the surface normal that still returns a clean reading.
/// `FAR_CLEAN_ANGLE_DEG` of 0 means that at max range even a head-on hit is only a flicker.
pub const CLOSE_CLEAN_ANGLE_DEG: f64 = 25.0;
pub const FAR_CLEAN_ANGLE_DEG: f64 = 0.0;
/// Extra degrees past the clean angle where the reading flickers. Close range is the 3–4° band.
pub const CLOSE_FLICKER_WIDTH_DEG: f64 = 20.5;
/// Total incidence angle, from the normal, that can still return anything at max range.
pub const FAR_OUTER_ANGLE_DEG: f64 = 5.0;
/// Half-width of the distance error on a flicker-band reading.
pub const FLICKER_NOISE_MM: f64 = 0.0;
/// Added to every returned reading, including clean ones and ones already in the flicker band.
pub const BASE_NOISE_MM: f64 = 0.0;
/// Chance a flicker-band sample is dropped instead of returned noisy.
pub const FLICKER_INVALID_PROBABILITY: f64 = 0.5;

/// Robot `WALL_LOWER_SIZE_BOUND` / `WALL_UPPER_SIZE_BOUND`. A return is a wall only inside this band.
pub const WALL_LOWER_SIZE_BOUND: f64 = 60.0;
pub const WALL_UPPER_SIZE_BOUND: f64 = 150.0;
/// Stand-in size for a live wall ray, the middle of the wall band.
pub const WALL_SIZE: f64 = (WALL_LOWER_SIZE_BOUND + WALL_UPPER_SIZE_BOUND) / 2.0;
/// Stand-in size for a live obstacle hit. Outside the band, so the filter ignores it.
pub const OBSTACLE_SIZE: f64 = 0.0;
pub fn size_is_wall(size: Option<f64>) -> bool {
    size_in_band(size, WALL_LOWER_SIZE_BOUND, WALL_UPPER_SIZE_BOUND)
}

pub fn size_in_band(size: Option<f64>, lower: f64, upper: f64) -> bool {
    size.is_some_and(|size| lower < size && size < upper)
}

/// Inches MCL should see for a raw logged millimeter reading.
/// Matches `Dsr::distance`: `mm / 25.4 + distance_offset`. Invalid samples never get here.
pub fn logged_distance_inches(raw_mm: f64, offset_in: f64) -> f64 {
    raw_mm / MM_PER_INCH + offset_in
}

/// Left, front, right, back. Robot `Dsr::new` / `MountedDistanceSensor::new` in `main.rs`.
pub const DISTANCE_OFFSETS_IN: [f64; 4] = [0.5, -0.25, 0.4, -0.25];

/// Live-sim angle model. The robot has no counterpart; its distance sensors are real.
#[derive(Clone, Copy, Debug)]
pub struct SensorModel {
    pub close_range_mm: f64,
    pub max_range_mm: f64,
    pub close_clean_angle_deg: f64,
    pub far_clean_angle_deg: f64,
    pub close_flicker_width_deg: f64,
    pub far_outer_angle_deg: f64,
    pub flicker_noise_mm: f64,
    pub base_noise_mm: f64,
    pub flicker_invalid_probability: f64,
    pub wall_lower: f64,
    pub wall_upper: f64,
}

impl SensorModel {
    pub fn robot() -> Self {
        Self {
            close_range_mm: CLOSE_RANGE_MM,
            max_range_mm: MAX_RANGE_MM,
            close_clean_angle_deg: CLOSE_CLEAN_ANGLE_DEG,
            far_clean_angle_deg: FAR_CLEAN_ANGLE_DEG,
            close_flicker_width_deg: CLOSE_FLICKER_WIDTH_DEG,
            far_outer_angle_deg: FAR_OUTER_ANGLE_DEG,
            flicker_noise_mm: FLICKER_NOISE_MM,
            base_noise_mm: BASE_NOISE_MM,
            flicker_invalid_probability: FLICKER_INVALID_PROBABILITY,
            wall_lower: WALL_LOWER_SIZE_BOUND,
            wall_upper: WALL_UPPER_SIZE_BOUND,
        }
    }

    pub fn max_range_inches(self) -> f64 {
        self.max_range_mm / MM_PER_INCH
    }

    /// Size written for a live wall hit, the middle of the wall band.
    pub fn wall_size(self) -> f64 {
        if self.wall_lower < self.wall_upper {
            (self.wall_lower + self.wall_upper) * 0.5
        } else {
            OBSTACLE_SIZE
        }
    }
}

/// A ray hit. `normal` is the unit normal pointing from the surface back toward the sensor.
#[derive(Clone, Copy, Debug)]
pub struct RayHit {
    pub distance: f64,
    pub normal: (f64, f64),
    pub obstacle: bool,
}

/// Axis-aligned obstacle in field inches. Sensors can hit these; the filter still expects only walls.
#[derive(Clone, Copy, Debug)]
pub struct FieldRect {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

impl FieldRect {
    pub fn from_corners(a: (f64, f64), b: (f64, f64)) -> Self {
        Self {
            min_x: a.0.min(b.0),
            min_y: a.1.min(b.1),
            max_x: a.0.max(b.0),
            max_y: a.1.max(b.1),
        }
    }

    pub fn width(self) -> f64 {
        self.max_x - self.min_x
    }

    pub fn height(self) -> f64 {
        self.max_y - self.min_y
    }

    /// Nearest positive hit of a unit ray against this rectangle, with the outward face normal.
    pub fn raycast(self, origin: (f64, f64), direction: (f64, f64)) -> Option<RayHit> {
        let (ox, oy) = origin;
        if ox > self.min_x && ox < self.max_x && oy > self.min_y && oy < self.max_y {
            return Some(RayHit {
                distance: 0.05,
                normal: (-direction.0, -direction.1),
                obstacle: true,
            });
        }

        let (dx, dy) = direction;
        let mut best: Option<RayHit> = None;
        if dx != 0.0 {
            let t_min = (self.min_x - ox) / dx;
            let t_max = (self.max_x - ox) / dx;
            consider_face(
                &mut best,
                t_min,
                oy + t_min * dy,
                self.min_y,
                self.max_y,
                (-1.0, 0.0),
            );
            consider_face(
                &mut best,
                t_max,
                oy + t_max * dy,
                self.min_y,
                self.max_y,
                (1.0, 0.0),
            );
        }
        if dy != 0.0 {
            let t_min = (self.min_y - oy) / dy;
            let t_max = (self.max_y - oy) / dy;
            consider_face(
                &mut best,
                t_min,
                ox + t_min * dx,
                self.min_x,
                self.max_x,
                (0.0, -1.0),
            );
            consider_face(
                &mut best,
                t_max,
                ox + t_max * dx,
                self.min_x,
                self.max_x,
                (0.0, 1.0),
            );
        }
        best
    }
}

fn consider_face(
    best: &mut Option<RayHit>,
    t: f64,
    cross: f64,
    cross_min: f64,
    cross_max: f64,
    normal: (f64, f64),
) {
    if t > 1e-4
        && (cross_min..=cross_max).contains(&cross)
        && best.map(|hit| t < hit.distance).unwrap_or(true)
    {
        *best = Some(RayHit {
            distance: t,
            normal,
            obstacle: true,
        });
    }
}

#[derive(Clone, Copy)]
pub struct SimSensor {
    pub local_offset: Pose,
    /// Geometric distance passed to MCL. Hardware distance corrections are not applied.
    pub distance: Option<f64>,
    /// Geometric distance to the closest hit, present only when the reading is valid.
    pub ray_length: Option<f64>,
    /// Sensor size return. `None` skips this sensor in `update_weight`.
    pub size: Option<f64>,
    /// Mount offset from the robot center, rotated into the field frame.
    pub global_offset: (f64, f64),
    pub global_heading: Heading,
    pub robot_pose: Pose,
}

impl SimSensor {
    pub fn new(local_offset: Pose) -> Self {
        Self {
            local_offset,
            distance: None,
            ray_length: None,
            size: None,
            global_offset: (0.0, 0.0),
            global_heading: Heading::new(crate::geom::Angle::ZERO),
            robot_pose: Pose::new(0.0, 0.0, crate::geom::Angle::ZERO),
        }
    }

    pub fn sense(&mut self, obstacles: &[FieldRect], rng: &mut impl Rng, model: &SensorModel) {
        let origin = sensor_mount(self.robot_pose, self.local_offset);
        let heading = Heading::new(self.robot_pose.heading + self.local_offset.heading);
        let direction = (heading.cos, heading.sin);
        let reading = raycast_scene(origin, direction, obstacles).and_then(|hit| {
            let incidence = incidence_degrees(direction, hit.normal);
            apply_sensor_model(hit.distance, incidence, rng, model)
                .map(|distance| (distance, hit.obstacle))
        });
        match reading {
            Some((distance, obstacle)) => {
                self.distance = Some(distance);
                self.ray_length = Some(distance);
                self.size = Some(if obstacle {
                    OBSTACLE_SIZE
                } else {
                    model.wall_size()
                });
            }
            None => {
                self.distance = None;
                self.ray_length = None;
                self.size = None;
            }
        }
    }

    /// Segment from this mount on `pose` out to the reported hit, in field inches.
    pub fn beam_from(&self, pose: Pose) -> Option<((f64, f64), (f64, f64))> {
        let length = self.ray_length?;
        let origin = sensor_mount(pose, self.local_offset);
        let heading = pose.heading + self.local_offset.heading;
        let end = (
            origin.0 + heading.cos() * length,
            origin.1 + heading.sin() * length,
        );
        Some((origin, end))
    }
}

/// Left, front, right, back. Mounts match chroma-temp `main.rs`.
///
/// The raycast is the true distance, so these live readings do not add
/// `DISTANCE_OFFSETS_IN`. Playback does: the log stores raw millimeters.
pub fn robot_sensors() -> [SimSensor; 4] {
    use crate::geom::Angle;
    [
        SimSensor::new(Pose::new(-0.25, 5.567, Angle::from_degrees(90.0))),
        SimSensor::new(Pose::new(1.630, 4.5555, Angle::from_degrees(0.0))),
        SimSensor::new(Pose::new(-0.25, -5.567, Angle::from_degrees(270.0))),
        SimSensor::new(Pose::new(-3.436, -4.263, Angle::from_degrees(180.0))),
    ]
}

pub fn sensor_mount(pose: Pose, local: Pose) -> (f64, f64) {
    let offset = CartesianVector::new(local.x, local.y).rotate(pose.heading);
    (pose.x + offset.x, pose.y + offset.y)
}

/// Closest positive hit of a ray against the four field edges.
/// `direction` is a unit vector. Distance is in inches.
pub fn raycast_walls(origin: (f64, f64), direction: (f64, f64)) -> Option<RayHit> {
    let (ox, oy) = origin;
    let (dx, dy) = direction;
    let mut best: Option<RayHit> = None;

    if dx != 0.0 {
        let (t, normal) = if dx > 0.0 {
            ((FIELD_WIDTH - ox) / dx, (-1.0, 0.0))
        } else {
            (-ox / dx, (1.0, 0.0))
        };
        if t > 0.0 {
            let y = oy + t * dy;
            if (0.0..=FIELD_HEIGHT).contains(&y) {
                consider_hit(&mut best, t, normal, false);
            }
        }
    }

    if dy != 0.0 {
        let (t, normal) = if dy > 0.0 {
            ((FIELD_HEIGHT - oy) / dy, (0.0, -1.0))
        } else {
            (-oy / dy, (0.0, 1.0))
        };
        if t > 0.0 {
            let x = ox + t * dx;
            if (0.0..=FIELD_WIDTH).contains(&x) {
                consider_hit(&mut best, t, normal, false);
            }
        }
    }

    best
}

fn consider_hit(best: &mut Option<RayHit>, t: f64, normal: (f64, f64), obstacle: bool) {
    if best.map(|hit| t < hit.distance).unwrap_or(true) {
        *best = Some(RayHit {
            distance: t,
            normal,
            obstacle,
        });
    }
}

/// Closest hit against the field walls or any obstacle.
pub fn raycast_scene(
    origin: (f64, f64),
    direction: (f64, f64),
    obstacles: &[FieldRect],
) -> Option<RayHit> {
    let mut best = raycast_walls(origin, direction);
    for obstacle in obstacles {
        if let Some(hit) = obstacle.raycast(origin, direction) {
            consider_hit(&mut best, hit.distance, hit.normal, true);
        }
    }
    best
}

/// Angle between the ray and the surface normal. 0° is head-on.
fn incidence_degrees(direction: (f64, f64), normal: (f64, f64)) -> f64 {
    let cos_from_normal = (-direction.0 * normal.0 - direction.1 * normal.1).clamp(-1.0, 1.0);
    cos_from_normal.acos().to_degrees()
}

fn mix_limit(distance_mm: f64, close: f64, far: f64, model: &SensorModel) -> f64 {
    let span = model.max_range_mm - model.close_range_mm;
    if distance_mm <= model.close_range_mm || span <= 0.0 {
        return close;
    }
    let t = ((distance_mm - model.close_range_mm) / span).clamp(0.0, 1.0);
    close + (far - close) * t
}

/// Turns a geometric hit into the distance the sensor would report, in inches.
pub fn apply_sensor_model(
    distance_in: f64,
    incidence_deg: f64,
    rng: &mut impl Rng,
    model: &SensorModel,
) -> Option<f64> {
    let distance_mm = distance_in * MM_PER_INCH;
    if distance_in > model.max_range_inches() {
        return None;
    }

    let clean = mix_limit(
        distance_mm,
        model.close_clean_angle_deg,
        model.far_clean_angle_deg,
        model,
    );
    let outer = mix_limit(
        distance_mm,
        model.close_clean_angle_deg + model.close_flicker_width_deg,
        model.far_outer_angle_deg,
        model,
    );

    if clean > 0.0 && incidence_deg <= clean {
        with_base_noise(distance_mm, rng, model.base_noise_mm)
    } else if incidence_deg <= outer {
        let drop = model.flicker_invalid_probability.clamp(0.0, 1.0);
        if rng.random_bool(drop) {
            return None;
        }
        let flicker_mm = (rng.random::<f64>() * 2.0 - 1.0) * model.flicker_noise_mm;
        with_base_noise(distance_mm + flicker_mm, rng, model.base_noise_mm)
    } else {
        None
    }
}

fn with_base_noise(distance_mm: f64, rng: &mut impl Rng, base_noise_mm: f64) -> Option<f64> {
    let noise_mm = (rng.random::<f64>() * 2.0 - 1.0) * base_noise_mm;
    let reported_mm = distance_mm + noise_mm;
    (reported_mm > 0.0).then_some(reported_mm / MM_PER_INCH)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Angle;
    use rand::rngs::SmallRng;
    use rand::SeedableRng;

    fn rng() -> SmallRng {
        SmallRng::seed_from_u64(1)
    }

    #[test]
    fn far_wall_is_out_of_range() {
        let mut sensor = SimSensor::new(Pose::new(0.0, 0.0, Angle::ZERO));
        let mut rng = rng();
        sensor.robot_pose = Pose::new(10.0, 70.0, Angle::ZERO);
        sensor.sense(&[], &mut rng, &SensorModel::robot());
        assert!(sensor.distance.is_none());
        assert!(sensor.ray_length.is_none());

        sensor.robot_pose.heading = Angle::from_degrees(180.0);
        sensor.sense(&[], &mut rng, &SensorModel::robot());
        let reported = sensor.distance.unwrap();
        assert!((reported - 10.0).abs() * MM_PER_INCH <= BASE_NOISE_MM + 1e-6);
        assert_eq!(sensor.size, Some(WALL_SIZE));
        assert!((sensor.ray_length.unwrap() - reported).abs() < 1e-9);
    }

    #[test]
    fn obstacle_in_front_shortens_the_reading() {
        let mut sensor = SimSensor::new(Pose::new(0.0, 0.0, Angle::ZERO));
        let mut rng = rng();
        sensor.robot_pose = Pose::new(10.0, 70.0, Angle::ZERO);
        let ahead = FieldRect::from_corners((30.0, 60.0), (40.0, 80.0));
        sensor.sense(&[ahead], &mut rng, &SensorModel::robot());
        assert!((sensor.distance.unwrap() - 20.0).abs() * MM_PER_INCH <= BASE_NOISE_MM + 1e-6);
        assert_eq!(sensor.size, Some(OBSTACLE_SIZE));

        sensor.robot_pose.heading = Angle::from_degrees(180.0);
        let behind = FieldRect::from_corners((4.0, 60.0), (6.0, 80.0));
        sensor.sense(&[behind], &mut rng, &SensorModel::robot());
        assert!((sensor.distance.unwrap() - 4.0).abs() * MM_PER_INCH <= BASE_NOISE_MM + 1e-6);
    }

    #[test]
    fn angle_window_shrinks_linearly_and_flickers_at_the_edge() {
        let mut rng = rng();
        let close = 200.0 / MM_PER_INCH;
        let model = SensorModel::robot();
        let clean = apply_sensor_model(close, CLOSE_CLEAN_ANGLE_DEG, &mut rng, &model).unwrap();
        assert!((clean - close).abs() * MM_PER_INCH <= BASE_NOISE_MM + 1e-6);
        assert!(apply_sensor_model(close, 50.0, &mut rng, &model).is_none());

        let mut saw_invalid = false;
        let mut saw_noisy = false;
        let flicker_at = CLOSE_CLEAN_ANGLE_DEG + CLOSE_FLICKER_WIDTH_DEG * 0.5;
        for _ in 0..80 {
            match apply_sensor_model(close, flicker_at, &mut rng, &model) {
                None => saw_invalid = true,
                Some(reading) => {
                    saw_noisy = true;
                    let error_mm = (reading - close).abs() * MM_PER_INCH;
                    assert!(error_mm <= FLICKER_NOISE_MM + BASE_NOISE_MM + 1e-6);
                }
            }
        }
        assert!(saw_invalid && saw_noisy);

        let mid = 2000.0 / MM_PER_INCH;
        let mid_clean = CLOSE_CLEAN_ANGLE_DEG
            + (FAR_CLEAN_ANGLE_DEG - CLOSE_CLEAN_ANGLE_DEG)
                * ((2000.0 - CLOSE_RANGE_MM) / (MAX_RANGE_MM - CLOSE_RANGE_MM));
        let mid_reading = apply_sensor_model(mid, mid_clean, &mut rng, &model).unwrap();
        assert!((mid_reading - mid).abs() * MM_PER_INCH <= BASE_NOISE_MM + 1e-6);
        assert!(apply_sensor_model(mid, 30.0, &mut rng, &model).is_none());

        let far = MAX_RANGE_MM / MM_PER_INCH;
        let mut far_invalid = false;
        let mut far_noisy = false;
        for _ in 0..80 {
            match apply_sensor_model(far, 0.0, &mut rng, &model) {
                None => far_invalid = true,
                Some(reading) => {
                    far_noisy = true;
                    let error_mm = (reading - far).abs() * MM_PER_INCH;
                    assert!(error_mm <= FLICKER_NOISE_MM + BASE_NOISE_MM + 1e-6);
                }
            }
        }
        assert!(far_invalid && far_noisy);
        assert!(apply_sensor_model(far, 6.0, &mut rng, &model).is_none());
        assert!(apply_sensor_model(far + 1.0, 0.0, &mut rng, &model).is_none());
    }

    #[test]
    fn logged_millimeters_gain_the_robot_offset() {
        assert!((logged_distance_inches(254.0, 0.5) - 10.5).abs() < 1e-9);
        assert!((logged_distance_inches(254.0, -0.25) - 9.75).abs() < 1e-9);
        assert!((logged_distance_inches(25.4, DISTANCE_OFFSETS_IN[0]) - 1.5).abs() < 1e-9);
    }
}
