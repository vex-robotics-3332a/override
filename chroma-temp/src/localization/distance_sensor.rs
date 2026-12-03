use alloc::rc::Rc;
use vexide::prelude::*;
use crate::helpers::Pose;
use crate::MM_PER_INCH;
use super::mcl::{MCLDistance, Heading};

pub struct MountedDistanceSensor {
    pub sensor: Rc<DistanceSensor>,
    pub offset: Pose,
    pub distance_offset: f64,

    value: Option<f64>,
    size: Option<f64>,
    global_offset: (f64, f64),
    global_heading: Heading,
}

impl MountedDistanceSensor {
    pub fn new(sensor: Rc<DistanceSensor>, offset: Pose, distance_offset: f64) -> Self {
        Self {
            sensor,
            offset,
            distance_offset,
            value: None,
            size: None,
            global_offset: (0.0, 0.0),
            global_heading: Heading::default(),
        }
    }
}

impl MCLDistance for MountedDistanceSensor {
    fn get_distance(&self) -> Option<f64> {
        self.value
    }

    fn get_size(&self) -> Option<f64> {
        self.size
    }

    fn get_local_offset(&self) -> Pose {
        self.offset
    }

    fn set_global_offset(&mut self, offset: (f64, f64)) {
        self.global_offset = offset;
    }

    fn get_global_offset(&self) -> (f64, f64) {
        self.global_offset
    }

    fn set_global_heading(&mut self, heading: Heading) {
        self.global_heading = heading;
    }

    fn get_global_heading(&self) -> Heading {
        self.global_heading
    }

    fn update(&mut self) {
        let object = &self.sensor.object().ok().flatten();
        self.value = object.as_ref().and_then(|object| {
            (object.distance != 0).then(|| object.distance as f64 / MM_PER_INCH + self.distance_offset)
        });

        self.size = object.as_ref().and_then(|object| object.relative_size.map(|size| size as f64))
    }
}