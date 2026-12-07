use std::ops::{Add, Sub};

/// Inner wall-to-wall field size, in inches. Origin is the corner at `(0, 0)`.
/// PASTE: robot `mcl.rs` `FIELD_WIDTH` / `FIELD_HEIGHT` when those change.
pub const FIELD_WIDTH: f64 = 140.5;
pub const FIELD_HEIGHT: f64 = 140.5;
/// Path-planner field art. The picture includes the 2" walls, so it is 4" larger
/// than the inner field. Field `(0, 0)` is the inside corner, not the image corner.
pub const FIELD_WALL_INCHES: f64 = 2.0;
pub const FIELD_IMAGE_INCHES: f64 = FIELD_WIDTH + FIELD_WALL_INCHES * 2.0;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Angle {
    radians: f64,
}

impl Angle {
    pub const ZERO: Self = Self { radians: 0.0 };

    pub fn from_degrees(degrees: f64) -> Self {
        Self {
            radians: degrees.to_radians(),
        }
    }

    pub fn from_radians(radians: f64) -> Self {
        Self { radians }
    }

    pub fn as_degrees(self) -> f64 {
        self.radians.to_degrees()
    }

    pub fn as_radians(self) -> f64 {
        self.radians
    }

    pub fn sin(self) -> f64 {
        self.radians.sin()
    }

    pub fn cos(self) -> f64 {
        self.radians.cos()
    }
}

impl Add for Angle {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self::from_radians(self.radians + rhs.radians)
    }
}

impl Sub for Angle {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self::from_radians(self.radians - rhs.radians)
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub heading: Angle,
}

impl Pose {
    pub fn new(x: f64, y: f64, heading: Angle) -> Self {
        Self { x, y, heading }
    }
}

/// Field-frame offset. `+x` is 0° and `+y` is 90°, before `rotate` is applied.
#[derive(Copy, Clone, Debug)]
pub struct CartesianVector {
    pub x: f64,
    pub y: f64,
}

impl CartesianVector {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Rotate counterclockwise. Matches `CartesianVector::rotate` in chroma-temp.
    pub fn rotate(self, angle: Angle) -> Self {
        let radians = angle.as_radians();
        Self::new(
            self.x * radians.cos() - self.y * radians.sin(),
            self.x * radians.sin() + self.y * radians.cos(),
        )
    }
}

/// Heading with sin/cos cached so each particle does not recompute them.
/// PASTE: robot `mcl.rs` `Heading` when that struct changes. `Heading::default`
/// in the robot file is not used here.
#[derive(Copy, Clone, Debug)]
pub struct Heading {
    /// Kept so the heading can be recovered without `atan2`. Weighting uses `sin` and `cos`.
    #[allow(dead_code)]
    pub angle: Angle,
    pub sin: f64,
    pub cos: f64,
}

impl Heading {
    pub fn new(angle: Angle) -> Self {
        Self {
            angle,
            sin: angle.sin(),
            cos: angle.cos(),
        }
    }
}
