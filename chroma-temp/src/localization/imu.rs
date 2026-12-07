use vexide::math::Angle;
use vexide::prelude::*;
use vexide::smart::imu::{CalibrateFuture, InertialError};

/// IMU with a fixed scale correction.
///
/// `offset_factor` turns raw rotation into real rotation:
/// `corrected = heading_reference + (raw - raw_reference) * offset_factor`.
pub struct Imu {
    sensor: InertialSensor,
    offset_factor: f64,
    raw_reference: f64,
    heading_reference: f64,
}

impl Imu {
    pub fn new(sensor: InertialSensor, offset_factor: f64) -> Self {
        Self {
            sensor,
            offset_factor,
            raw_reference: 0.0,
            heading_reference: 0.0,
        }
    }

    pub fn calibrate(&mut self) -> CalibrateFuture<'_> {
        self.sensor.calibrate()
    }

    /// CW+ heading, scaled, wrapped to [0°, 360°).
    pub fn heading(&self) -> Result<Angle, InertialError> {
        let raw = self.sensor.rotation()?.as_degrees();
        let corrected = self.heading_reference + (raw - self.raw_reference) * self.offset_factor;
        Ok(Angle::from_degrees(corrected).wrapped_full())
    }

    /// Pins the current raw rotation to `heading`. Later reads scale from here.
    pub fn set_heading(&mut self, heading: Angle) -> Result<(), InertialError> {
        self.raw_reference = self.sensor.rotation()?.as_degrees();
        self.heading_reference = heading.as_degrees();
        Ok(())
    }
}
