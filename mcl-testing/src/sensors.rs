use crate::geom::{CartesianVector, Heading, Pose, FIELD_HEIGHT, FIELD_WIDTH};

pub const MM_PER_INCH: f64 = 25.4;
/// VEX V5 distance sensor maximum, 2000 mm, in inches.
pub const MAX_RANGE_INCHES: f64 = 2000.0 / MM_PER_INCH;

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

    /// Nearest positive hit of a unit ray against this rectangle.
    pub fn raycast(self, origin: (f64, f64), direction: (f64, f64)) -> Option<f64> {
        let (ox, oy) = origin;
        let (dx, dy) = direction;
        let mut t_near = f64::NEG_INFINITY;
        let mut t_far = f64::INFINITY;

        if !slab(ox, dx, self.min_x, self.max_x, &mut t_near, &mut t_far) {
            return None;
        }
        if !slab(oy, dy, self.min_y, self.max_y, &mut t_near, &mut t_far) {
            return None;
        }
        if t_far < 0.0 {
            return None;
        }
        if t_near > 1e-4 {
            Some(t_near)
        } else if t_far > 1e-4 {
            // Ray starts inside the rectangle, so the sensor is already against it.
            Some(0.05)
        } else {
            None
        }
    }
}

fn slab(
    origin: f64,
    direction: f64,
    min: f64,
    max: f64,
    t_near: &mut f64,
    t_far: &mut f64,
) -> bool {
    if direction.abs() < 1e-12 {
        return (min..=max).contains(&origin);
    }
    let inv = 1.0 / direction;
    let mut t1 = (min - origin) * inv;
    let mut t2 = (max - origin) * inv;
    if t1 > t2 {
        std::mem::swap(&mut t1, &mut t2);
    }
    *t_near = t_near.max(t1);
    *t_far = t_far.min(t2);
    *t_near <= *t_far
}

#[derive(Clone, Copy)]
pub struct SimSensor {
    pub local_offset: Pose,
    /// Geometric distance passed to MCL. Hardware distance corrections are not applied.
    pub distance: Option<f64>,
    /// Geometric distance to the closest hit, present only when the reading is valid.
    pub ray_length: Option<f64>,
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
            global_offset: (0.0, 0.0),
            global_heading: Heading::new(crate::geom::Angle::ZERO),
            robot_pose: Pose::new(0.0, 0.0, crate::geom::Angle::ZERO),
        }
    }

    pub fn sense(&mut self, obstacles: &[FieldRect]) {
        let origin = sensor_mount(self.robot_pose, self.local_offset);
        let heading = Heading::new(self.robot_pose.heading + self.local_offset.heading);
        let direction = (heading.cos, heading.sin);
        match raycast_scene(origin, direction, obstacles) {
            Some(ray) if ray <= MAX_RANGE_INCHES => {
                self.ray_length = Some(ray);
                self.distance = Some(ray);
            }
            _ => {
                self.ray_length = None;
                self.distance = None;
            }
        }
    }

    /// Segment from the mount to the wall hit, in field inches.
    pub fn beam(&self) -> Option<((f64, f64), (f64, f64))> {
        let length = self.ray_length?;
        let origin = sensor_mount(self.robot_pose, self.local_offset);
        let heading = self.robot_pose.heading + self.local_offset.heading;
        let end = (
            origin.0 + heading.cos() * length,
            origin.1 + heading.sin() * length,
        );
        Some((origin, end))
    }
}

/// Left, front, right, back. Mounts match chroma-temp `main.rs`.
///
/// The physical sensors also add a fixed correction after the millimeter-to-inch
/// conversion (left +0.5, front -0.25, right +0.4, back -0.25) to cancel hardware
/// bias. Those are not applied here: the raycast is already the true distance.
pub fn robot_sensors() -> [SimSensor; 4] {
    use crate::geom::Angle;
    [
        SimSensor::new(Pose::new(-0.25, 5.567, Angle::from_degrees(90.0))),
        SimSensor::new(Pose::new(4.5555, 1.630, Angle::from_degrees(0.0))),
        SimSensor::new(Pose::new(-0.25, -5.567, Angle::from_degrees(270.0))),
        SimSensor::new(Pose::new(-3.436, -4.263, Angle::from_degrees(180.0))),
    ]
}

pub fn sensor_mount(pose: Pose, local: Pose) -> (f64, f64) {
    let offset = CartesianVector::new(local.x, local.y).rotate(pose.heading);
    (pose.x + offset.x, pose.y + offset.y)
}

/// Closest positive hit of a ray against the four field edges.
/// `direction` is a unit vector. Returns distance in inches.
pub fn raycast_walls(origin: (f64, f64), direction: (f64, f64)) -> Option<f64> {
    let (ox, oy) = origin;
    let (dx, dy) = direction;
    let mut best = f64::INFINITY;

    if dx != 0.0 {
        let t = if dx > 0.0 {
            (FIELD_WIDTH - ox) / dx
        } else {
            -ox / dx
        };
        if t > 0.0 {
            let y = oy + t * dy;
            if (0.0..=FIELD_HEIGHT).contains(&y) {
                best = best.min(t);
            }
        }
    }

    if dy != 0.0 {
        let t = if dy > 0.0 {
            (FIELD_HEIGHT - oy) / dy
        } else {
            -oy / dy
        };
        if t > 0.0 {
            let x = ox + t * dx;
            if (0.0..=FIELD_WIDTH).contains(&x) {
                best = best.min(t);
            }
        }
    }

    best.is_finite().then_some(best)
}

/// Closest hit against the field walls or any obstacle. Walls remain behind the rectangles.
pub fn raycast_scene(
    origin: (f64, f64),
    direction: (f64, f64),
    obstacles: &[FieldRect],
) -> Option<f64> {
    let mut best = raycast_walls(origin, direction);
    for obstacle in obstacles {
        if let Some(hit) = obstacle.raycast(origin, direction) {
            best = Some(best.map_or(hit, |current| current.min(hit)));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Angle;

    #[test]
    fn far_wall_is_out_of_range() {
        let mut sensor = SimSensor::new(Pose::new(0.0, 0.0, Angle::ZERO));
        sensor.robot_pose = Pose::new(10.0, 70.0, Angle::ZERO);
        sensor.sense(&[]);
        assert!(sensor.distance.is_none());
        assert!(sensor.ray_length.is_none());

        sensor.robot_pose.heading = Angle::from_degrees(180.0);
        sensor.sense(&[]);
        let ray = sensor.ray_length.unwrap();
        assert!((ray - 10.0).abs() < 1e-6);
        assert!((sensor.distance.unwrap() - ray).abs() < 1e-9);
    }

    #[test]
    fn obstacle_in_front_shortens_the_reading() {
        let mut sensor = SimSensor::new(Pose::new(0.0, 0.0, Angle::ZERO));
        sensor.robot_pose = Pose::new(10.0, 70.0, Angle::ZERO);
        let ahead = FieldRect::from_corners((30.0, 60.0), (40.0, 80.0));
        sensor.sense(&[ahead]);
        assert!((sensor.distance.unwrap() - 20.0).abs() < 1e-6);

        sensor.robot_pose.heading = Angle::from_degrees(180.0);
        let behind = FieldRect::from_corners((4.0, 60.0), (6.0, 80.0));
        sensor.sense(&[behind]);
        assert!((sensor.distance.unwrap() - 4.0).abs() < 1e-6);
    }
}
