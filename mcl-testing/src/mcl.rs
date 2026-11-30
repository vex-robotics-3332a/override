use std::time::{SystemTime, UNIX_EPOCH};

use rand::distr::Distribution;
use rand::rngs::SmallRng;
use rand::SeedableRng;
use rand_distr::{Normal, Uniform};

use crate::geom::{Angle, Heading, Pose, FIELD_HEIGHT, FIELD_WIDTH};
use crate::sensors::{FieldRect, SimSensor};

const GAUSSIAN_FACTOR: f64 = 1.0;
const GAUSSIAN_STDEV: f64 = 10.0;
const GAUSSIAN_FLOOR: f64 = 0.01;

fn gaussian(error: f64) -> f64 {
    GAUSSIAN_FACTOR * (-0.5 * (error / GAUSSIAN_STDEV).powi(2)).exp()
        / (GAUSSIAN_STDEV * (2.0 * std::f64::consts::PI).sqrt())
        + GAUSSIAN_FLOOR
}

/// Distance from `position` along `heading` to the first field wall.
/// Same closed form as `Particle::get_distance_error` in chroma-temp.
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

    pub fn update_pos(&mut self, x: f64, y: f64) {
        self.x += x;
        self.y += y;
    }

    pub fn get_distance_error(&self, sensor: &SimSensor, distance: f64) -> f64 {
        let sensor_position = (
            sensor.global_offset.0 + self.x,
            sensor.global_offset.1 + self.y,
        );
        (wall_distance(sensor_position, &sensor.global_heading) - distance).abs()
    }

    pub fn update_weight(&mut self, sensor: &SimSensor) {
        if let Some(distance) = sensor.distance {
            let distance_error = self.get_distance_error(sensor, distance);
            self.weight *= gaussian(distance_error);
        }
    }
}

pub struct Lidar {
    pub sensors: [SimSensor; 4],
    pub obstacles: Vec<FieldRect>,
}

impl Lidar {
    pub fn new(sensors: [SimSensor; 4]) -> Self {
        Self {
            sensors,
            obstacles: Vec::new(),
        }
    }

    pub fn set_true_pose(&mut self, pose: Pose) {
        for sensor in &mut self.sensors {
            sensor.robot_pose = pose;
        }
    }

    pub fn update_offsets(&mut self, robot_heading: Angle) {
        for sensor in &mut self.sensors {
            let sensor_vector =
                crate::geom::CartesianVector::new(sensor.local_offset.x, sensor.local_offset.y)
                    .rotate(robot_heading);
            sensor.global_offset = (sensor_vector.x, sensor_vector.y);
            sensor.global_heading = Heading::new(robot_heading + sensor.local_offset.heading);
        }
    }

    pub fn update_distance_readings(&mut self) {
        let obstacles = self.obstacles.clone();
        for sensor in &mut self.sensors {
            sensor.sense(&obstacles);
        }
    }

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
    rng: SmallRng,
}

impl<const PARTICLE_AMOUNT: usize> MCL<PARTICLE_AMOUNT> {
    pub fn new(lidar: Lidar, xy_noise: f64) -> Self {
        Self {
            lidar,
            particles: [Particle::default(); PARTICLE_AMOUNT],
            average_pose: Pose::new(0.0, 0.0, Angle::ZERO),
            xy_noise,
            rng: SmallRng::seed_from_u64(clock_seed()),
        }
    }

    /// Gaussian cloud around a known guess. The simulator starts from `scatter_uniform` instead.
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn initialize(&mut self, starting_pose: Pose) {
        let noise = Normal::new(0.0, self.xy_noise).expect("xy_noise must be non-negative");
        for particle in &mut self.particles {
            particle.x = starting_pose.x + noise.sample(&mut self.rng);
            particle.y = starting_pose.y + noise.sample(&mut self.rng);
            particle.weight = 1.0;
        }
        self.average_pose = starting_pose;
    }

    /// Uniform draw over the field, for a global-localization demo.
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

    fn update_particles(&mut self, pose_gain: Pose) {
        let noise = Normal::new(0.0, self.xy_noise).expect("xy_noise must be non-negative");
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
                self.particles[particle_index].update_weight(&sensor);
            }
        }
    }

    fn cumulative_weights(&self) -> [f64; PARTICLE_AMOUNT] {
        let mut current_sum = 0.0;
        std::array::from_fn(|index| {
            current_sum += self.particles[index].weight;
            current_sum
        })
    }

    fn sample_slices(&mut self) -> [f64; PARTICLE_AMOUNT] {
        let total = self
            .particles
            .iter()
            .fold(0.0, |sum, particle| sum + particle.weight);
        let stride = total / PARTICLE_AMOUNT as f64;
        let offset = Uniform::new(0.0, stride).unwrap().sample(&mut self.rng);
        std::array::from_fn(|k| offset + k as f64 * stride)
    }

    pub fn resample(&mut self) {
        let cumulative = self.cumulative_weights();
        let slices = self.sample_slices();
        let mut new_particles = [Particle::default(); PARTICLE_AMOUNT];

        let mut cumulative_index: usize = 0;
        for (new_index, slice) in slices.into_iter().enumerate() {
            while cumulative_index + 1 < PARTICLE_AMOUNT && slice > cumulative[cumulative_index] {
                cumulative_index += 1;
            }
            new_particles[new_index] = self.particles[cumulative_index];
        }
        self.particles = new_particles;
    }

    pub fn tick(&mut self, pose_gain: Pose, robot_heading: Angle) {
        self.lidar.update_distance_readings();
        self.lidar.update_offsets(robot_heading);

        if !self.lidar.is_all_invalid() {
            self.update_particles(pose_gain);
            self.resample();
        } else {
            for particle in &mut self.particles {
                particle.update_pos(pose_gain.x, pose_gain.y);
            }
        }

        self.recompute_average(robot_heading);
    }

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
                let ray =
                    raycast_walls((x, y), (heading.cos, heading.sin)).expect("ray hits a wall");
                let predicted = wall_distance((x, y), &heading);
                assert!(
                    (ray - predicted).abs() < 1e-6,
                    "ray {ray} predicted {predicted} at ({x}, {y}) heading {degrees}"
                );
            }
        }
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
        let truth = Pose::new(40.0, 100.0, Angle::from_degrees(15.0));
        mcl.scatter_uniform(truth.heading);
        mcl.set_true_pose(truth);
        for _ in 0..40 {
            mcl.tick(Pose::new(0.0, 0.0, Angle::ZERO), truth.heading);
        }
        let error = ((mcl.average_pose.x - truth.x).powi(2)
            + (mcl.average_pose.y - truth.y).powi(2))
        .sqrt();
        assert!(error < 6.0, "mean error {error}");
    }
}
