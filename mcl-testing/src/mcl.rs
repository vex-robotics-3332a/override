// Desktop copy of chroma-temp/src/localization/mcl.rs.
//
// When that file changes, paste the matching function over the block marked
// PASTE below, then rename the vexide bits:
//   vexide::math::Angle          -> crate::geom::Angle
//   Heading                      -> crate::geom::Heading (the struct lives in geom.rs)
//   Pose / CartesianVector       -> crate::geom
//   FIELD_WIDTH / FIELD_HEIGHT   -> crate::geom (not this file)
//   &dyn MCLDistance             -> &SimSensor
//   sensor.get_distance()        -> sensor.distance
//   sensor.get_size()            -> sensor.size
//   sensor.get_global_offset()   -> sensor.global_offset
//   sensor.get_global_heading()  -> sensor.global_heading
//   sensor.get_local_offset()    -> sensor.local_offset
//   vexide::time::user_uptime()  -> clock_seed()
//   core::f64                    -> std::f64
// The robot spells the setup function `initalize`. This file spells it `initialize`.
//
// Do not paste Lidar::update_distance_readings: the sim raycasts instead of
// pinging hardware. Leave scatter_uniform, set_true_pose, hit_count, obstacles,
// and the sensor rng alone. Robot `resample` already clamps
// `index + 1 < PARTICLE_AMOUNT`. `get_cumu_weight_list` and `get_slices` are
// still in the robot file, but `resample` does not call them.

use std::time::{SystemTime, UNIX_EPOCH};

use rand::distr::Distribution;
use rand::rngs::SmallRng;
use rand::SeedableRng;
use rand_distr::{Normal, Uniform};

use crate::geom::{Angle, Heading, Pose, FIELD_HEIGHT, FIELD_WIDTH};
use crate::sensors::{
    size_in_band, FieldRect, SensorModel, SimSensor, WALL_LOWER_SIZE_BOUND, WALL_UPPER_SIZE_BOUND,
};

// PASTE: robot `GAUSSIAN_*` and `gaussian`.
const GAUSSIAN_FACTOR: f64 = 1.0;
const GAUSSIAN_STDEV: f64 = 2.5;
const GAUSSIAN_FLOOR: f64 = 0.01;

#[derive(Clone, Copy, Debug)]
pub struct WeightModel {
    pub factor: f64,
    pub stdev: f64,
    pub floor: f64,
    pub wall_lower: f64,
    pub wall_upper: f64,
}

impl WeightModel {
    pub fn robot() -> Self {
        Self {
            factor: GAUSSIAN_FACTOR,
            stdev: GAUSSIAN_STDEV,
            floor: GAUSSIAN_FLOOR,
            wall_lower: WALL_LOWER_SIZE_BOUND,
            wall_upper: WALL_UPPER_SIZE_BOUND,
        }
    }

    pub fn accepts(self, size: Option<f64>) -> bool {
        size_in_band(size, self.wall_lower, self.wall_upper)
    }
}

fn gaussian(error: f64, model: &WeightModel) -> f64 {
    let stdev = if model.stdev.is_finite() {
        model.stdev.max(1e-6)
    } else {
        1e-6
    };
    model.factor * (-0.5 * (error / stdev).powi(2)).exp()
        / (stdev * (2.0 * std::f64::consts::PI).sqrt())
        + model.floor
}

// PASTE: the x_dist / y_dist match in robot `Particle::get_distance_error`.
// Kept as its own function so the raycast test can call it. The `.abs()` difference
// stays in `get_distance_error` below.
pub fn wall_distance(position: (f64, f64), heading: &Heading) -> f64 {
    let x_dist = match heading.cos {
        x if x == 0.0 => f64::INFINITY,
        x if x > 0.0 => (FIELD_WIDTH - position.0) / heading.cos,
        x if x < 0.0 => -position.0 / heading.cos,
        _ => unreachable!(),
    };
    let x_dist = if x_dist > 0.0 { x_dist } else { f64::INFINITY };

    let y_dist = match heading.sin {
        y if y == 0.0 => f64::INFINITY,
        y if y > 0.0 => (FIELD_HEIGHT - position.1) / heading.sin,
        y if y < 0.0 => -position.1 / heading.sin,
        _ => unreachable!(),
    };
    let y_dist = if y_dist > 0.0 { y_dist } else { f64::INFINITY };

    x_dist.min(y_dist)
}

#[derive(Copy, Clone)]
pub struct Particle {
    pub x: f64,
    pub y: f64,
    pub weight: f64,
}

impl Particle {
    pub fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            weight: 1.0,
        }
    }

    // PASTE: robot `Particle::update_pos`.
    pub fn update_pos(&mut self, x: f64, y: f64) {
        self.x += x;
        self.y += y;
    }

    // PASTE: robot `Particle::get_distance_error`, using the names in the file header.
    pub fn get_distance_error(&self, sensor: &SimSensor, distance: f64) -> f64 {
        let sensor_position = (
            sensor.global_offset.0 + self.x,
            sensor.global_offset.1 + self.y,
        );
        (wall_distance(sensor_position, &sensor.global_heading) - distance).abs()
    }

    // PASTE: robot `Particle::update_weight`. A size outside (60, 150) leaves the weight alone.
    pub fn update_weight(&mut self, sensor: &SimSensor, model: &WeightModel) {
        if let Some(distance) = sensor.distance {
            if model.accepts(sensor.size) {
                let distance_error = self.get_distance_error(sensor, distance);
                self.weight *= gaussian(distance_error, model);
            }
        }
    }
}

pub struct Lidar {
    pub sensors: [SimSensor; 4],
    pub obstacles: Vec<FieldRect>,
    /// Sim-only. When set, `update_distance_readings` keeps the latched sample.
    pub hold_readings: bool,
    pub model: SensorModel,
    rng: SmallRng,
}

impl Lidar {
    pub fn new(sensors: [SimSensor; 4]) -> Self {
        Self {
            sensors,
            obstacles: Vec::new(),
            hold_readings: false,
            model: SensorModel::robot(),
            rng: SmallRng::seed_from_u64(clock_seed()),
        }
    }

    pub fn set_true_pose(&mut self, pose: Pose) {
        for sensor in &mut self.sensors {
            sensor.robot_pose = pose;
        }
    }

    // PASTE: robot `Lidar::update_offsets`.
    pub fn update_offsets(&mut self, robot_heading: Angle) {
        for sensor in &mut self.sensors {
            let sensor_vector =
                crate::geom::CartesianVector::new(sensor.local_offset.x, sensor.local_offset.y)
                    .rotate(robot_heading);
            sensor.global_offset = (sensor_vector.x, sensor_vector.y);
            sensor.global_heading = Heading::new(robot_heading + sensor.local_offset.heading);
        }
    }

    // Sim-only. Do not paste robot `Lidar::update_distance_readings` (that pings hardware).
    // The brain loop still calls this at 100 Hz. `hold_readings` skips the raycast so a
    // sample is latched until the next 33 ms sensor update.
    pub fn update_distance_readings(&mut self) {
        if self.hold_readings {
            return;
        }
        let model = self.model;
        let obstacles = self.obstacles.clone();
        for sensor in &mut self.sensors {
            sensor.sense(&obstacles, &mut self.rng, &model);
        }
    }

    // PASTE: robot `Lidar::is_all_invalid`.
    pub fn is_all_invalid(&self) -> bool {
        self.sensors.iter().all(|sensor| sensor.distance.is_none())
    }

    pub fn hit_count(&self) -> usize {
        self.sensors
            .iter()
            .filter(|sensor| sensor.distance.is_some())
            .count()
    }
}

pub struct MCL<const PARTICLE_AMOUNT: usize> {
    pub lidar: Lidar,
    pub particles: [Particle; PARTICLE_AMOUNT],
    pub average_pose: Pose,
    pub xy_noise: f64,
    pub weight_model: WeightModel,
    rng: SmallRng,
}

impl<const PARTICLE_AMOUNT: usize> MCL<PARTICLE_AMOUNT> {
    pub fn new(lidar: Lidar, xy_noise: f64) -> Self {
        Self {
            lidar,
            particles: [Particle::default(); PARTICLE_AMOUNT],
            average_pose: Pose::new(0.0, 0.0, Angle::ZERO),
            xy_noise,
            weight_model: WeightModel::robot(),
            // Robot file seeds from vexide::time::user_uptime(). Keep clock_seed().
            rng: SmallRng::seed_from_u64(clock_seed()),
        }
    }

    // PASTE: robot `MCL::initalize` (spelled that way in the robot file).
    // The simulator starts from `scatter_uniform` instead.
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn initialize(&mut self, starting_pose: Pose) {
        let sigma = if self.xy_noise.is_finite() {
            self.xy_noise.max(0.0)
        } else {
            0.0
        };
        let noise = Normal::new(0.0, sigma).expect("xy_noise must be non-negative");
        for particle in &mut self.particles {
            particle.x = starting_pose.x + noise.sample(&mut self.rng);
            particle.y = starting_pose.y + noise.sample(&mut self.rng);
        }
        self.average_pose = starting_pose;
    }

    // Sim-only. Not in the robot file.
    pub fn scatter_uniform(&mut self, heading: Angle) {
        let x_dist = Uniform::new(0.0, FIELD_WIDTH).unwrap();
        let y_dist = Uniform::new(0.0, FIELD_HEIGHT).unwrap();
        for particle in &mut self.particles {
            particle.x = x_dist.sample(&mut self.rng);
            particle.y = y_dist.sample(&mut self.rng);
            particle.weight = 1.0;
        }
        self.recompute_average(heading);
    }

    pub fn set_true_pose(&mut self, pose: Pose) {
        self.lidar.set_true_pose(pose);
    }

    /// Sim-only. Drops the whole belief on `pose`: every particle and the average.
    pub fn place_belief(&mut self, pose: Pose) {
        for particle in &mut self.particles {
            particle.x = pose.x;
            particle.y = pose.y;
            particle.weight = 1.0;
        }
        self.average_pose = pose;
    }

    // PASTE: robot `MCL::update_particles`. `robot_heading` is unused there too.
    fn update_particles(&mut self, pose_gain: Pose, robot_heading: Angle) {
        let _ = robot_heading;
        let sigma = if self.xy_noise.is_finite() {
            self.xy_noise.max(0.0)
        } else {
            0.0
        };
        let noise = Normal::new(0.0, sigma).expect("xy_noise must be non-negative");
        let model = self.weight_model;
        for particle in &mut self.particles {
            let x = pose_gain.x + noise.sample(&mut self.rng);
            let y = pose_gain.y + noise.sample(&mut self.rng);
            particle.update_pos(x, y);
        }

        for particle in &mut self.particles {
            particle.weight = 1.0;
        }

        for sensor_index in 0..self.lidar.sensors.len() {
            for particle_index in 0..PARTICLE_AMOUNT {
                let sensor = self.lidar.sensors[sensor_index];
                self.particles[particle_index].update_weight(&sensor, &model);
            }
        }
    }

    // PASTE: robot `MCL::resample`. The running sum already stops at the last particle.
    pub fn resample(&mut self) {
        let mut cumu = self.particles[0].weight;
        let total = self
            .particles
            .iter()
            .fold(0.0, |weight_sum, particle| particle.weight + weight_sum);
        let stride = total / PARTICLE_AMOUNT as f64;
        let offset = Uniform::new(0.0, stride).unwrap().sample(&mut self.rng);
        let mut new_particles = [Particle::default(); PARTICLE_AMOUNT];

        let mut index: usize = 0;
        for k in 0..PARTICLE_AMOUNT {
            let slice = offset + k as f64 * stride;
            while slice > cumu && index + 1 < PARTICLE_AMOUNT {
                index += 1;
                cumu += self.particles[index].weight;
            }
            new_particles[k] = self.particles[index];
        }

        self.particles = new_particles;
    }

    // PASTE: robot `MCL::tick`. The average at the bottom is `recompute_average`.
    pub fn tick(&mut self, pose_gain: Pose, robot_heading: Angle) {
        self.lidar.update_distance_readings();
        self.lidar.update_offsets(robot_heading);

        if !self.lidar.is_all_invalid() {
            self.update_particles(pose_gain, robot_heading);
            self.resample();
        } else {
            for particle in &mut self.particles {
                particle.update_pos(pose_gain.x, pose_gain.y);
            }
        }

        self.recompute_average(robot_heading);
    }

    // PASTE: the x_average / y_average block at the end of robot `MCL::tick`.
    pub fn recompute_average(&mut self, heading: Angle) {
        let count = PARTICLE_AMOUNT as f64;
        let x = self
            .particles
            .iter()
            .fold(0.0, |total, particle| total + particle.x)
            / count;
        let y = self
            .particles
            .iter()
            .fold(0.0, |total, particle| total + particle.y)
            / count;
        self.average_pose = Pose::new(x, y, heading);
    }

    pub fn save(&self) -> FilterSnapshot<PARTICLE_AMOUNT> {
        FilterSnapshot {
            particles: self.particles,
            average_pose: self.average_pose,
            sensors: self.lidar.sensors,
            obstacles: self.lidar.obstacles.clone(),
            hold_readings: self.lidar.hold_readings,
            lidar_rng: self.lidar.rng.clone(),
            mcl_rng: self.rng.clone(),
        }
    }

    pub fn restore(&mut self, snapshot: &FilterSnapshot<PARTICLE_AMOUNT>) {
        self.particles = snapshot.particles;
        self.average_pose = snapshot.average_pose;
        self.lidar.sensors = snapshot.sensors;
        self.lidar.obstacles = snapshot.obstacles.clone();
        self.lidar.hold_readings = snapshot.hold_readings;
        self.lidar.rng = snapshot.lidar_rng.clone();
        self.rng = snapshot.mcl_rng.clone();
    }
}

#[derive(Clone)]
pub struct FilterSnapshot<const PARTICLE_AMOUNT: usize> {
    particles: [Particle; PARTICLE_AMOUNT],
    average_pose: Pose,
    sensors: [SimSensor; 4],
    obstacles: Vec<FieldRect>,
    hold_readings: bool,
    lidar_rng: SmallRng,
    mcl_rng: SmallRng,
}

fn clock_seed() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|elapsed| elapsed.as_micros() as u64)
        .unwrap_or(0xA5A5_A5A5)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensors::{raycast_walls, robot_sensors};

    #[test]
    fn place_belief_puts_every_particle_and_the_average_on_the_pose() {
        let mut mcl = MCL::<8>::new(Lidar::new(robot_sensors()), 0.2);
        for (index, particle) in mcl.particles.iter_mut().enumerate() {
            particle.x = index as f64;
            particle.y = 100.0;
            particle.weight = 0.25;
        }
        let pose = Pose::new(30.0, 40.0, Angle::from_degrees(15.0));
        mcl.place_belief(pose);
        assert_eq!(mcl.average_pose.x, 30.0);
        assert_eq!(mcl.average_pose.y, 40.0);
        assert!((mcl.average_pose.heading.as_degrees() - 15.0).abs() < 1e-9);
        assert!(mcl.particles.iter().all(|particle| {
            particle.x == 30.0 && particle.y == 40.0 && particle.weight == 1.0
        }));
    }

    #[test]
    fn raycast_matches_wall_distance_inside_field() {
        let points = [
            (20.0, 30.0),
            (70.25, 70.25),
            (120.0, 15.0),
            (10.0, 130.0),
            (100.0, 100.0),
        ];
        let degrees = [
            0.0, 15.0, 45.0, 90.0, 120.0, 180.0, 210.0, 270.0, 315.0, 350.0,
        ];
        for (x, y) in points {
            for degrees in degrees {
                let heading = Heading::new(Angle::from_degrees(degrees));
                let ray = raycast_walls((x, y), (heading.cos, heading.sin))
                    .expect("ray hits a wall")
                    .distance;
                let predicted = wall_distance((x, y), &heading);
                assert!(
                    (ray - predicted).abs() < 1e-6,
                    "ray {ray} predicted {predicted} at ({x}, {y}) heading {degrees}"
                );
            }
        }
    }

    #[test]
    fn size_outside_the_wall_band_does_not_change_weight() {
        let mut sensor = robot_sensors()[1];
        sensor.global_heading = Heading::new(Angle::ZERO);
        sensor.distance = Some(10.0);
        sensor.size = Some(0.0);
        let mut particle = Particle {
            x: 50.0,
            y: 70.0,
            weight: 1.0,
        };
        let model = WeightModel::robot();
        particle.update_weight(&sensor, &model);
        assert_eq!(particle.weight, 1.0);

        sensor.size = None;
        particle.update_weight(&sensor, &model);
        assert_eq!(particle.weight, 1.0);

        sensor.size = Some(105.0);
        particle.update_weight(&sensor, &model);
        assert!(particle.weight < 1.0);
    }

    #[test]
    fn initialize_centers_on_guess() {
        let mut mcl = MCL::<32>::new(Lidar::new(robot_sensors()), 0.01);
        let start = Pose::new(30.0, 80.0, Angle::from_degrees(10.0));
        mcl.initialize(start);
        let mean_x = mcl.particles.iter().map(|particle| particle.x).sum::<f64>() / 32.0;
        let mean_y = mcl.particles.iter().map(|particle| particle.y).sum::<f64>() / 32.0;
        assert!((mean_x - 30.0).abs() < 0.1);
        assert!((mean_y - 80.0).abs() < 0.1);
    }

    #[test]
    fn stationary_ticks_pull_mean_toward_truth() {
        let mut mcl = MCL::<300>::new(Lidar::new(robot_sensors()), 0.05);
        let truth = Pose::new(50.0, 70.0, Angle::ZERO);
        mcl.scatter_uniform(truth.heading);
        mcl.set_true_pose(truth);
        for _ in 0..80 {
            mcl.tick(Pose::new(0.0, 0.0, Angle::ZERO), truth.heading);
        }
        let error = ((mcl.average_pose.x - truth.x).powi(2)
            + (mcl.average_pose.y - truth.y).powi(2))
        .sqrt();
        assert!(error < 10.0, "mean error {error}");
    }
}
