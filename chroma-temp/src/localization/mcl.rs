// yes i'm finally doing this

use std::{array, cmp::min};

use rand::SeedableRng;
use rand::distr::Distribution;
use rand::rngs::SmallRng;
use rand_distr::{Normal, Uniform};

use vexide::{math::Angle, prelude::*};
use crate::helpers::*;
use crate::Instant;
use crate::telemetry;

pub const FIELD_WIDTH: f64 = 140.5;
pub const FIELD_HEIGHT: f64 = 140.5;

pub const WALL_LOWER_SIZE_BOUND: f64 = 60.0;
pub const WALL_UPPER_SIZE_BOUND: f64 = 150.0;

//by storing imu heading as a precomputed object we can avoid VERY expensive trig calcs for each particle
//we're also not correcting heading cuz FUCK THAT (and imu has a drift of >1° over 2 min)

const GAUSSIAN_FACTOR: f64 = 1.0;
const GAUSSIAN_STDEV: f64 = 2.5;
const GAUSSIAN_FLOOR: f64 = 0.01;

fn gaussian(error: f64) -> f64 {
    GAUSSIAN_FACTOR * (-0.5 * (error / GAUSSIAN_STDEV).powi(2)).exp()
        / (GAUSSIAN_STDEV * (2.0 * core::f64::consts::PI).sqrt()) + GAUSSIAN_FLOOR
}

#[derive(Copy, Clone)]
pub struct Heading {
    angle: Angle,
    sin: f64,
    cos: f64
}

impl Heading {
    pub fn new(angle: Angle) -> Self {
        Self {
            angle,
            sin: angle.sin(),
            cos: angle.cos()
        }
    }

    pub fn default() -> Self {
        Self {
            angle: Angle::ZERO,
            sin: 0.0,
            cos: 0.0
        }
    }
}

pub trait MCLDistance {
    fn get_distance(&self) -> Option<f64>;
    fn get_size(&self) -> Option<f64>;
    fn get_local_offset(&self) -> Pose;

    fn set_global_offset(&mut self, offset: (f64, f64)); 
    fn get_global_offset(&self) -> (f64, f64);

    fn set_global_heading(&mut self, heading: Heading);
    fn get_global_heading(&self) -> Heading;

    fn update(&mut self);
}

//sensor bundler
pub struct Lidar {
    pub sensors: Vec<Box<dyn MCLDistance>>,
}

impl Lidar {
    pub fn new(sensors: Vec<Box<dyn MCLDistance>>) -> Self {
        Self { sensors } 
    }

    pub fn update_offsets(&mut self, robot_heading: Angle) {
        for sensor in &mut self.sensors {
            //rah
            //updates a global offset (x,y from the center of robor) and heading to precompute trig funcs
            let mut sensor_vector = CartesianVector::new(sensor.get_local_offset().x, sensor.get_local_offset().y);
            sensor_vector = sensor_vector.rotate(robot_heading);
            
            let sensor_heading = Heading::new(robot_heading + sensor.get_local_offset().heading);

            sensor.set_global_offset((sensor_vector.x, sensor_vector.y));
            sensor.set_global_heading(sensor_heading);
        }
    }

    pub fn update_distance_readings(&mut self) {
        //pings each sensor to grab fresh readings
        for sensor in &mut self.sensors {
            sensor.update();
        }
    }

    /// The sensor's reading, if the object it sees is wall-sized.
    fn wall_distance(sensor: &dyn MCLDistance) -> Option<f64> {
        let size = sensor.get_size()?;
        if !(WALL_LOWER_SIZE_BOUND < size && size < WALL_UPPER_SIZE_BOUND) {
            return None;
        }
        sensor.get_distance()
    }

    /// Resampling without a wall reading weighs every particle equally, which only throws away spread.
    pub fn has_wall_reading(&self) -> bool {
        self.sensors.iter().any(|sensor| Self::wall_distance(&**sensor).is_some())
    }
}

#[derive(Copy, Clone)]
pub struct Particle {
    pub x: f64,
    pub y: f64,
    pub weight: f64
}

impl Particle {
    pub fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            weight: 1.0
        }
    }

    pub fn update_pos(&mut self, x: f64, y: f64) {
        self.x += x;
        self.y += y;
    }

    pub fn get_distance_error(&self, sensor: &dyn MCLDistance, distance: f64) -> f64 {
        let sensor_position = (sensor.get_global_offset().0 + self.x, sensor.get_global_offset().1 + self.y);
        let sensor_heading = sensor.get_global_heading();

        let x_dist = match sensor_heading.cos {
            x if x == 0.0 || !x.is_finite() => f64::INFINITY,
            x if x > 0.0 => (FIELD_WIDTH - sensor_position.0) / sensor_heading.cos,
            x => -sensor_position.0 / x,
        };
        let x_dist = if x_dist > 0.0 { x_dist } else { f64::INFINITY };

        let y_dist = match sensor_heading.sin {
            x if x == 0.0 || !x.is_finite() => f64::INFINITY,
            x if x > 0.0 => (FIELD_HEIGHT - sensor_position.1) / sensor_heading.sin,
            x => -sensor_position.1 / x,
        };
        let y_dist = if y_dist > 0.0 { y_dist } else { f64::INFINITY };

        (x_dist.min(y_dist) - distance).abs()
    }

    pub fn update_weight(&mut self, sensor: &dyn MCLDistance, distance: f64) {
        self.weight *= gaussian(self.get_distance_error(sensor, distance));
    }
}

pub struct MCL<const PARTICLE_AMOUNT: usize> {
    pub lidar: Lidar,
    pub particles: [Particle; PARTICLE_AMOUNT],
    pub average_pose: Pose,
    pub xy_noise: f64,
    rng: SmallRng,
    new_particles: [Particle; PARTICLE_AMOUNT]
}

impl<const PARTICLE_AMOUNT: usize> MCL<PARTICLE_AMOUNT> {
    pub fn new(lidar: Lidar, xy_noise: f64) -> Self {
        Self {
            lidar,
            particles: [Particle::default(); PARTICLE_AMOUNT],
            average_pose: Pose::new(0.0, 0.0, Angle::ZERO),
            xy_noise,
            rng: SmallRng::seed_from_u64(vexide::time::user_uptime().as_micros() as u64),
            new_particles: [Particle::default(); PARTICLE_AMOUNT]
        }
    }

    pub fn initalize(&mut self, starting_pose: Pose) {
        let noise = Normal::new(0.0, self.xy_noise).expect("what dumbahh set xynoise to negative");
        for particle in &mut self.particles {
            let x = starting_pose.x + noise.sample(&mut self.rng);
            let y = starting_pose.y + noise.sample(&mut self.rng);
            particle.x = x;
            particle.y = y;
        }
        self.average_pose = starting_pose;
    }

    pub fn update_particles(&mut self, pose_gain: Pose, robot_heading: Angle) {
        let noise = Normal::new(0.0, self.xy_noise).expect("what dumbahh set xynoise to negative");
        
        for particle in &mut self.particles {
            let x = pose_gain.x + noise.sample(&mut self.rng);
            let y = pose_gain.y + noise.sample(&mut self.rng);
            particle.update_pos(x, y);
        }
        // pre-weighting step: we need everything to be at 1.0 first
        for particle in &mut self.particles {
            particle.weight = 1.0;
        }
        
        
        for sensor in &self.lidar.sensors {
            let sensor = &**sensor;
            let Some(distance) = Lidar::wall_distance(sensor) else { continue };
            for particle in &mut self.particles {
                particle.update_weight(sensor, distance);
            }
        }
    }

    pub fn resample(&mut self) -> Option<(f64, f64)> {
        let mut cumu = self.particles[0].weight;
        let total = self.particles.iter().fold(0.0, |weight_sum, p| p.weight + weight_sum);
        let stride = total / PARTICLE_AMOUNT as f64;
        let Ok(offset_distribution) = Uniform::new(0.0, stride) else {
            return None;
        };
        let slice_offset = offset_distribution.sample(&mut self.rng); 
        let mut x_average= 0.0;
        let mut y_average = 0.0;
        
        let mut index: usize = 0;
        for k in 0..PARTICLE_AMOUNT {
            let slice = slice_offset + k as f64 * stride;
            while slice > cumu && index + 1 < PARTICLE_AMOUNT{
                index += 1;
                cumu += self.particles[index].weight;
            }
            self.new_particles[k] = self.particles[index];
            x_average += self.particles[index].x;
            y_average += self.particles[index].y;
        }
        
        core::mem::swap(&mut self.particles, &mut self.new_particles);

        Some((x_average / PARTICLE_AMOUNT as f64, y_average / PARTICLE_AMOUNT as f64))
    }

    fn mean_position(&self) -> (f64, f64) {
        let (x_total, y_total) = self.particles.iter().fold((0.0, 0.0), |(x, y), particle| (x + particle.x, y + particle.y));
        (x_total / PARTICLE_AMOUNT as f64, y_total / PARTICLE_AMOUNT as f64)
    }

    pub fn tick(&mut self, pose_gain: Pose, robot_heading: Angle) {
        //Ticks MCL and updates average pose
        self.lidar.update_distance_readings();
        self.lidar.update_offsets(robot_heading);

        let resampled_average = if self.lidar.has_wall_reading() {
            self.update_particles(pose_gain, robot_heading);
            self.resample()
        } else {
            for particle in &mut self.particles {
                particle.update_pos(pose_gain.x, pose_gain.y);
            }
            None
        };

        let (x_average, y_average) = resampled_average.unwrap_or_else(|| self.mean_position());
        self.average_pose = Pose::new(x_average, y_average, robot_heading);
    }
}

#[cfg(test)]

//vibe cdoed stuff ()
mod sim {
    use super::*;

    struct FixedBeam {
        offset: Pose,
        distance: Option<f64>,
        size: Option<f64>,
        global_offset: (f64, f64),
        global_heading: Heading,
    }

    impl MCLDistance for FixedBeam {
        fn get_distance(&self) -> Option<f64> { self.distance }
        fn get_size(&self) -> Option<f64> { self.size }
        fn get_local_offset(&self) -> Pose { self.offset }
        fn set_global_offset(&mut self, offset: (f64, f64)) { self.global_offset = offset; }
        fn get_global_offset(&self) -> (f64, f64) { self.global_offset }
        fn set_global_heading(&mut self, heading: Heading) { self.global_heading = heading; }
        fn get_global_heading(&self) -> Heading { self.global_heading }
        fn update(&mut self) {}
    }

    fn beam(offset: Pose, distance: Option<f64>) -> FixedBeam {
        FixedBeam {
            offset,
            distance,
            size: Some((WALL_LOWER_SIZE_BOUND + WALL_UPPER_SIZE_BOUND) / 2.0),
            global_offset: (0.0, 0.0),
            global_heading: Heading::default(),
        }
    }

    fn predicted(particle: Particle, offset: Pose, heading: Angle) -> f64 {
        let mut sensor = beam(offset, None);
        let rotated = CartesianVector::new(offset.x, offset.y).rotate(heading);
        sensor.set_global_offset((rotated.x, rotated.y));
        sensor.set_global_heading(Heading::new(heading + offset.heading));
        particle.get_distance_error(&sensor, 0.0)
    }

    #[test]
    fn axis_aligned_beams_hit_the_facing_wall() {
        let robot = Particle { x: 70.0, y: 100.0, weight: 1.0 };
        let heading = Angle::ZERO;
        let front = predicted(robot, Pose::new(4.5555, 1.630, Angle::ZERO), heading);
        let left = predicted(robot, Pose::new(-0.25, 5.567, Angle::from_degrees(90.0)), heading);
        let right = predicted(robot, Pose::new(-0.25, -5.567, Angle::from_degrees(270.0)), heading);
        let back = predicted(robot, Pose::new(-3.436, -4.263, Angle::from_degrees(180.0)), heading);

        assert!((front - (FIELD_WIDTH - 74.5555)).abs() < 1e-6, "front {front}");
        assert!((left - (FIELD_HEIGHT - 105.567)).abs() < 1e-6, "left {left}");
        assert!((right - 94.433).abs() < 1e-6, "right {right}");
        assert!((back - 66.564).abs() < 1e-6, "back {back}");
    }

    #[test]
    fn filter_stays_on_a_pose_that_matches_the_beams() {
        let truth = Pose::new(70.0, 100.0, Angle::ZERO);
        let offsets = [
            (Pose::new(4.5555, 1.630, Angle::ZERO), -0.25),
            (Pose::new(-0.25, 5.567, Angle::from_degrees(90.0)), 0.5),
            (Pose::new(-0.25, -5.567, Angle::from_degrees(270.0)), 0.4),
            (Pose::new(-3.436, -4.263, Angle::from_degrees(180.0)), -0.25),
        ];
        let origin = Particle { x: truth.x, y: truth.y, weight: 1.0 };
        let sensors: Vec<Box<dyn MCLDistance>> = offsets.iter().map(|(offset, distance_offset)| {
            let reading = predicted(origin, *offset, truth.heading) + distance_offset;
            Box::new(beam(*offset, Some(reading))) as Box<dyn MCLDistance>
        }).collect();

        let mut mcl = MCL::<200>::new(Lidar::new(sensors), 0.5);
        mcl.initalize(truth);
        for _ in 0..40 {
            mcl.tick(Pose::new(0.0, 0.0, Angle::ZERO), truth.heading);
        }

        let error = ((mcl.average_pose.x - truth.x).powi(2) + (mcl.average_pose.y - truth.y).powi(2)).sqrt();
        assert!(error < 8.0, "cloud walked to ({:.2}, {:.2}), {error:.2} inches off", mcl.average_pose.x, mcl.average_pose.y);
    }

    #[test]
    fn readings_that_are_not_wall_sized_leave_the_cloud_alone() {
        let mut small_object = beam(Pose::new(4.5555, 1.630, Angle::ZERO), Some(20.0));
        small_object.size = Some(WALL_LOWER_SIZE_BOUND - 10.0);
        let mut mcl = MCL::<200>::new(Lidar::new(vec![Box::new(small_object)]), 0.5);
        mcl.initalize(Pose::new(70.0, 100.0, Angle::ZERO));
        let before: Vec<(f64, f64)> = mcl.particles.iter().map(|p| (p.x, p.y)).collect();

        mcl.tick(Pose::new(1.0, -2.0, Angle::ZERO), Angle::ZERO);

        for (particle, (x, y)) in mcl.particles.iter().zip(before) {
            assert_eq!((particle.x, particle.y), (x + 1.0, y - 2.0));
        }
        let (x, y) = mcl.mean_position();
        assert_eq!((mcl.average_pose.x, mcl.average_pose.y), (x, y));
    }
}