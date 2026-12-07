//! Values the Settings tab can change while the simulator is running.
//! Defaults match the robot. The angle-noise fields are simulator-only.

use crate::geom::{Angle, Pose};
use crate::mcl::{WeightModel, MCL};
use crate::playback::PlaybackSession;
use crate::sensors::{
    robot_sensors, SensorModel, BASE_NOISE_MM, CLOSE_CLEAN_ANGLE_DEG, CLOSE_FLICKER_WIDTH_DEG,
    CLOSE_RANGE_MM, DISTANCE_OFFSETS_IN, FAR_CLEAN_ANGLE_DEG, FAR_OUTER_ANGLE_DEG,
    FLICKER_INVALID_PROBABILITY, FLICKER_NOISE_MM, MAX_RANGE_MM, WALL_LOWER_SIZE_BOUND,
    WALL_UPPER_SIZE_BOUND,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldArt {
    Match,
    Skills,
}

#[derive(Clone, Copy)]
pub struct Tuning {
    pub xy_noise: f64,
    pub gaussian_factor: f64,
    pub gaussian_stdev: f64,
    pub gaussian_floor: f64,
    pub wall_lower: f64,
    pub wall_upper: f64,
    pub close_range_mm: f64,
    pub max_range_mm: f64,
    pub close_clean_angle_deg: f64,
    pub far_clean_angle_deg: f64,
    pub close_flicker_width_deg: f64,
    pub far_outer_angle_deg: f64,
    pub flicker_noise_mm: f64,
    pub base_noise_mm: f64,
    pub flicker_invalid_probability: f64,
    pub distance_offsets: [f64; 4],
    pub mounts: [Pose; 4],
    pub linear_speed: f64,
    pub turn_speed_deg: f64,
    pub sensor_period_ms: f64,
    pub field_opacity: f32,
    pub field: FieldArt,
    pub body_length: f64,
    pub body_width: f64,
    pub tracking_forward: f64,
    pub image_width: f64,
    pub image_offset_x: f64,
    pub image_offset_y: f64,
    pub image_rotation: f64,
    pub image_opacity: f32,
    pub show_odom: bool,
    pub show_mcl: bool,
}

impl Tuning {
    pub fn robot() -> Self {
        let mounts = robot_sensors().map(|sensor| sensor.local_offset);
        Self {
            xy_noise: 0.1,
            gaussian_factor: 1.0,
            gaussian_stdev: 2.5,
            gaussian_floor: 0.01,
            wall_lower: WALL_LOWER_SIZE_BOUND,
            wall_upper: WALL_UPPER_SIZE_BOUND,
            close_range_mm: CLOSE_RANGE_MM,
            max_range_mm: MAX_RANGE_MM,
            close_clean_angle_deg: CLOSE_CLEAN_ANGLE_DEG,
            far_clean_angle_deg: FAR_CLEAN_ANGLE_DEG,
            close_flicker_width_deg: CLOSE_FLICKER_WIDTH_DEG,
            far_outer_angle_deg: FAR_OUTER_ANGLE_DEG,
            flicker_noise_mm: FLICKER_NOISE_MM,
            base_noise_mm: BASE_NOISE_MM,
            flicker_invalid_probability: FLICKER_INVALID_PROBABILITY,
            distance_offsets: DISTANCE_OFFSETS_IN,
            mounts,
            linear_speed: 40.0,
            turn_speed_deg: 90.0,
            sensor_period_ms: 33.0,
            field_opacity: 0.8,
            field: FieldArt::Match,
            body_length: 15.5,
            body_width: 13.5,
            tracking_forward: 2.0,
            image_width: 15.5,
            image_offset_x: 0.0,
            image_offset_y: 0.0,
            image_rotation: 0.0,
            image_opacity: 0.85,
            show_odom: true,
            show_mcl: true,
        }
    }

    pub fn body_min_x(self) -> f64 {
        -self.tracking_forward - self.body_length / 2.0
    }

    pub fn body_max_x(self) -> f64 {
        -self.tracking_forward + self.body_length / 2.0
    }

    pub fn body_min_y(self) -> f64 {
        -self.body_width / 2.0
    }

    pub fn body_max_y(self) -> f64 {
        self.body_width / 2.0
    }

    pub fn sensor_period_s(self) -> f64 {
        (self.sensor_period_ms.max(1.0)) / 1000.0
    }

    pub fn weight_model(self) -> WeightModel {
        WeightModel {
            factor: self.gaussian_factor,
            stdev: self.gaussian_stdev.max(1e-6),
            floor: self.gaussian_floor,
            wall_lower: self.wall_lower,
            wall_upper: self.wall_upper,
        }
    }

    pub fn sensor_model(self) -> SensorModel {
        SensorModel {
            close_range_mm: self.close_range_mm,
            max_range_mm: self.max_range_mm.max(self.close_range_mm + 1.0),
            close_clean_angle_deg: self.close_clean_angle_deg,
            far_clean_angle_deg: self.far_clean_angle_deg,
            close_flicker_width_deg: self.close_flicker_width_deg.max(0.0),
            far_outer_angle_deg: self.far_outer_angle_deg.max(0.0),
            flicker_noise_mm: self.flicker_noise_mm.max(0.0),
            base_noise_mm: self.base_noise_mm.max(0.0),
            flicker_invalid_probability: self.flicker_invalid_probability.clamp(0.0, 1.0),
            wall_lower: self.wall_lower,
            wall_upper: self.wall_upper,
        }
    }

    pub fn apply_filter<const N: usize>(&self, filter: &mut MCL<N>) {
        filter.xy_noise = if self.xy_noise.is_finite() {
            self.xy_noise.max(0.0)
        } else {
            0.0
        };
        filter.weight_model = self.weight_model();
        filter.lidar.model = self.sensor_model();
        for (sensor, mount) in filter.lidar.sensors.iter_mut().zip(self.mounts) {
            sensor.local_offset = mount;
        }
    }

    pub fn apply_playback<const N: usize>(&self, session: &mut PlaybackSession<N>) {
        session.noise = if self.xy_noise.is_finite() {
            self.xy_noise.max(0.0)
        } else {
            0.0
        };
        session.distance_offsets = self.distance_offsets;
        self.apply_filter(&mut session.filter);
        session.rewrite_latched_distances();
    }
}

/// One editable number. The discriminant is the index into the settings text boxes.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Knob {
    XyNoise = 0,
    GaussianFactor,
    GaussianStdev,
    GaussianFloor,
    WallLower,
    WallUpper,
    LinearSpeed,
    TurnSpeed,
    SensorPeriod,
    CloseRange,
    MaxRange,
    CloseClean,
    FarClean,
    FlickerWidth,
    FarOuter,
    FlickerNoise,
    BaseNoise,
    FlickerDrop,
    OffsetLeft,
    OffsetFront,
    OffsetRight,
    OffsetBack,
    MountLeftX,
    MountLeftY,
    MountLeftH,
    MountFrontX,
    MountFrontY,
    MountFrontH,
    MountRightX,
    MountRightY,
    MountRightH,
    MountBackX,
    MountBackY,
    MountBackH,
    BodyLength,
    BodyWidth,
    TrackingForward,
    ImageWidth,
    ImageOffsetX,
    ImageOffsetY,
    ImageRotation,
    ImageOpacity,
}

pub const KNOB_COUNT: usize = Knob::ImageOpacity as usize + 1;

impl Knob {
    pub fn label(self) -> &'static str {
        match self {
            Knob::XyNoise => "XY noise (in)",
            Knob::GaussianFactor => "Gaussian factor",
            Knob::GaussianStdev => "Gaussian stdev (in)",
            Knob::GaussianFloor => "Gaussian floor",
            Knob::WallLower => "Wall size min",
            Knob::WallUpper => "Wall size max",
            Knob::LinearSpeed => "Drive speed (in/s)",
            Knob::TurnSpeed => "Turn speed (deg/s)",
            Knob::SensorPeriod => "Sensor period (ms)",
            Knob::CloseRange => "Close range (mm)",
            Knob::MaxRange => "Max range (mm)",
            Knob::CloseClean => "Close clean angle",
            Knob::FarClean => "Far clean angle",
            Knob::FlickerWidth => "Close flicker width",
            Knob::FarOuter => "Far outer angle",
            Knob::FlickerNoise => "Flicker noise (mm)",
            Knob::BaseNoise => "Base noise (mm)",
            Knob::FlickerDrop => "Flicker drop chance",
            Knob::OffsetLeft => "Left offset (in)",
            Knob::OffsetFront => "Front offset (in)",
            Knob::OffsetRight => "Right offset (in)",
            Knob::OffsetBack => "Back offset (in)",
            Knob::MountLeftX => "Left mount x",
            Knob::MountLeftY => "Left mount y",
            Knob::MountLeftH => "Left mount heading",
            Knob::MountFrontX => "Front mount x",
            Knob::MountFrontY => "Front mount y",
            Knob::MountFrontH => "Front mount heading",
            Knob::MountRightX => "Right mount x",
            Knob::MountRightY => "Right mount y",
            Knob::MountRightH => "Right mount heading",
            Knob::MountBackX => "Back mount x",
            Knob::MountBackY => "Back mount y",
            Knob::MountBackH => "Back mount heading",
            Knob::BodyLength => "Length, front to back (in)",
            Knob::BodyWidth => "Width, across the front (in)",
            Knob::TrackingForward => "Tracking center forward (in)",
            Knob::ImageWidth => "Image width (in)",
            Knob::ImageOffsetX => "Image offset x",
            Knob::ImageOffsetY => "Image offset y",
            Knob::ImageRotation => "Image rotation",
            Knob::ImageOpacity => "Image opacity",
        }
    }
}

const KNOBS: [Knob; KNOB_COUNT] = [
    Knob::XyNoise,
    Knob::GaussianFactor,
    Knob::GaussianStdev,
    Knob::GaussianFloor,
    Knob::WallLower,
    Knob::WallUpper,
    Knob::LinearSpeed,
    Knob::TurnSpeed,
    Knob::SensorPeriod,
    Knob::CloseRange,
    Knob::MaxRange,
    Knob::CloseClean,
    Knob::FarClean,
    Knob::FlickerWidth,
    Knob::FarOuter,
    Knob::FlickerNoise,
    Knob::BaseNoise,
    Knob::FlickerDrop,
    Knob::OffsetLeft,
    Knob::OffsetFront,
    Knob::OffsetRight,
    Knob::OffsetBack,
    Knob::MountLeftX,
    Knob::MountLeftY,
    Knob::MountLeftH,
    Knob::MountFrontX,
    Knob::MountFrontY,
    Knob::MountFrontH,
    Knob::MountRightX,
    Knob::MountRightY,
    Knob::MountRightH,
    Knob::MountBackX,
    Knob::MountBackY,
    Knob::MountBackH,
    Knob::BodyLength,
    Knob::BodyWidth,
    Knob::TrackingForward,
    Knob::ImageWidth,
    Knob::ImageOffsetX,
    Knob::ImageOffsetY,
    Knob::ImageRotation,
    Knob::ImageOpacity,
];

pub fn knob_at(index: usize) -> Knob {
    KNOBS[index]
}

impl Tuning {
    pub fn get(&self, knob: Knob) -> f64 {
        match knob {
            Knob::XyNoise => self.xy_noise,
            Knob::GaussianFactor => self.gaussian_factor,
            Knob::GaussianStdev => self.gaussian_stdev,
            Knob::GaussianFloor => self.gaussian_floor,
            Knob::WallLower => self.wall_lower,
            Knob::WallUpper => self.wall_upper,
            Knob::LinearSpeed => self.linear_speed,
            Knob::TurnSpeed => self.turn_speed_deg,
            Knob::SensorPeriod => self.sensor_period_ms,
            Knob::CloseRange => self.close_range_mm,
            Knob::MaxRange => self.max_range_mm,
            Knob::CloseClean => self.close_clean_angle_deg,
            Knob::FarClean => self.far_clean_angle_deg,
            Knob::FlickerWidth => self.close_flicker_width_deg,
            Knob::FarOuter => self.far_outer_angle_deg,
            Knob::FlickerNoise => self.flicker_noise_mm,
            Knob::BaseNoise => self.base_noise_mm,
            Knob::FlickerDrop => self.flicker_invalid_probability,
            Knob::OffsetLeft => self.distance_offsets[0],
            Knob::OffsetFront => self.distance_offsets[1],
            Knob::OffsetRight => self.distance_offsets[2],
            Knob::OffsetBack => self.distance_offsets[3],
            Knob::MountLeftX => self.mounts[0].x,
            Knob::MountLeftY => self.mounts[0].y,
            Knob::MountLeftH => self.mounts[0].heading.as_degrees(),
            Knob::MountFrontX => self.mounts[1].x,
            Knob::MountFrontY => self.mounts[1].y,
            Knob::MountFrontH => self.mounts[1].heading.as_degrees(),
            Knob::MountRightX => self.mounts[2].x,
            Knob::MountRightY => self.mounts[2].y,
            Knob::MountRightH => self.mounts[2].heading.as_degrees(),
            Knob::MountBackX => self.mounts[3].x,
            Knob::MountBackY => self.mounts[3].y,
            Knob::MountBackH => self.mounts[3].heading.as_degrees(),
            Knob::BodyLength => self.body_length,
            Knob::BodyWidth => self.body_width,
            Knob::TrackingForward => self.tracking_forward,
            Knob::ImageWidth => self.image_width,
            Knob::ImageOffsetX => self.image_offset_x,
            Knob::ImageOffsetY => self.image_offset_y,
            Knob::ImageRotation => self.image_rotation,
            Knob::ImageOpacity => self.image_opacity as f64,
        }
    }

    pub fn set(&mut self, knob: Knob, value: f64) {
        let finite = if value.is_finite() { value } else { 0.0 };
        match knob {
            Knob::XyNoise => self.xy_noise = finite.max(0.0),
            Knob::GaussianFactor => self.gaussian_factor = finite,
            Knob::GaussianStdev => self.gaussian_stdev = finite.max(1e-4),
            Knob::GaussianFloor => self.gaussian_floor = finite.max(0.0),
            Knob::WallLower => self.wall_lower = finite,
            Knob::WallUpper => self.wall_upper = finite,
            Knob::LinearSpeed => self.linear_speed = finite.max(0.0),
            Knob::TurnSpeed => self.turn_speed_deg = finite.max(0.0),
            Knob::SensorPeriod => self.sensor_period_ms = finite.max(1.0),
            Knob::CloseRange => self.close_range_mm = finite.max(0.0),
            Knob::MaxRange => self.max_range_mm = finite.max(1.0),
            Knob::CloseClean => self.close_clean_angle_deg = finite.max(0.0),
            Knob::FarClean => self.far_clean_angle_deg = finite.max(0.0),
            Knob::FlickerWidth => self.close_flicker_width_deg = finite.max(0.0),
            Knob::FarOuter => self.far_outer_angle_deg = finite.max(0.0),
            Knob::FlickerNoise => self.flicker_noise_mm = finite.max(0.0),
            Knob::BaseNoise => self.base_noise_mm = finite.max(0.0),
            Knob::FlickerDrop => self.flicker_invalid_probability = finite.clamp(0.0, 1.0),
            Knob::OffsetLeft => self.distance_offsets[0] = finite,
            Knob::OffsetFront => self.distance_offsets[1] = finite,
            Knob::OffsetRight => self.distance_offsets[2] = finite,
            Knob::OffsetBack => self.distance_offsets[3] = finite,
            Knob::MountLeftX => self.mounts[0].x = finite,
            Knob::MountLeftY => self.mounts[0].y = finite,
            Knob::MountLeftH => self.mounts[0].heading = Angle::from_degrees(finite),
            Knob::MountFrontX => self.mounts[1].x = finite,
            Knob::MountFrontY => self.mounts[1].y = finite,
            Knob::MountFrontH => self.mounts[1].heading = Angle::from_degrees(finite),
            Knob::MountRightX => self.mounts[2].x = finite,
            Knob::MountRightY => self.mounts[2].y = finite,
            Knob::MountRightH => self.mounts[2].heading = Angle::from_degrees(finite),
            Knob::MountBackX => self.mounts[3].x = finite,
            Knob::MountBackY => self.mounts[3].y = finite,
            Knob::MountBackH => self.mounts[3].heading = Angle::from_degrees(finite),
            Knob::BodyLength => self.body_length = finite.max(1.0),
            Knob::BodyWidth => self.body_width = finite.max(1.0),
            Knob::TrackingForward => self.tracking_forward = finite,
            Knob::ImageWidth => self.image_width = finite.max(0.5),
            Knob::ImageOffsetX => self.image_offset_x = finite,
            Knob::ImageOffsetY => self.image_offset_y = finite,
            Knob::ImageRotation => self.image_rotation = finite,
            Knob::ImageOpacity => self.image_opacity = finite.clamp(0.0, 1.0) as f32,
        }
    }
}

pub fn format_num(value: f64) -> String {
    let mut text = format!("{value:.4}");
    if text.contains('.') {
        while text.ends_with('0') {
            text.pop();
        }
        if text.ends_with('.') {
            text.pop();
        }
    }
    text
}
