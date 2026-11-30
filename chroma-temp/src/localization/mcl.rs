// yes i'm finally doing this

use std::{array, unreachable, cmp::min};

use rand::SeedableRng;
use rand::distr::Distribution;
use rand::rngs::SmallRng;
use rand_distr::{Normal, Uniform};

use vexide::{math::Angle, prelude::*};
use crate::helpers::*;

pub const FIELD_WIDTH: f64 = 140.5;
pub const FIELD_HEIGHT: f64 = 140.5;

//by storing imu heading as a precomputed object we can avoid VERY expensive trig calcs for each particle
//we're also not correcting heading cuz FUCK THAT (and imu has a drift of >1° over 2 min)

const GAUSSIAN_FACTOR: f64 = 1.0;
const GAUSSIAN_STDEV: f64 = 10.0;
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

    pub fn is_all_invalid(&self) -> bool {
        for sensor in &self.sensors {
            if let Some(_) = sensor.get_distance() {
                return false;
            }
        }
        true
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
            x if x == 0.0 => f64::INFINITY,
            x if x > 0.0 => (FIELD_WIDTH - sensor_position.0) / sensor_heading.cos,
            x if x < 0.0 => -sensor_position.0 / sensor_heading.cos,
            _ => unreachable!()
        };
        let x_dist = if x_dist > 0.0 { x_dist } else { f64::INFINITY };

        let y_dist = match sensor_heading.sin {
            x if x == 0.0 => f64::INFINITY,
            x if x > 0.0 => (FIELD_HEIGHT - sensor_position.1) / sensor_heading.sin,
            x if x < 0.0 => -sensor_position.1 / sensor_heading.sin,
            _ => unreachable!()
        };
        let y_dist = if y_dist > 0.0 { y_dist } else { f64::INFINITY };

        (x_dist.min(y_dist) - distance).abs()
    }

    pub fn update_weight(&mut self, sensor: &dyn MCLDistance) {
        if let Some(distance) = sensor.get_distance() {
            let distance_error = self.get_distance_error(sensor, distance);
            self.weight *= gaussian(distance_error);
        }
    }
}

pub struct MCL<const PARTICLE_AMOUNT: usize> {
    pub lidar: Lidar,
    pub particle_count: usize,
    pub particles: [Particle; PARTICLE_AMOUNT],
    pub average_pose: Pose,
    pub xy_noise: f64,
    rng: SmallRng,
}

impl<const PARTICLE_AMOUNT: usize> MCL<PARTICLE_AMOUNT> {
    pub fn new(lidar: Lidar, xy_noise: f64) -> Self {
        Self {
            lidar,
            particle_count: PARTICLE_AMOUNT,
            particles: [Particle::default(); PARTICLE_AMOUNT],
            average_pose: Pose::new(0.0, 0.0, Angle::ZERO),
            xy_noise,
            rng: SmallRng::seed_from_u64(vexide::time::user_uptime().as_micros() as u64),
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

        for sensor in &mut self.lidar.sensors {
            let unpackaged_sensor = &**sensor;
            for particle in &mut self.particles {
                particle.update_weight(unpackaged_sensor);
            }
        }
    }

    fn get_cumu_weight_list(&self) -> [f64; PARTICLE_AMOUNT] {
        let mut current_sum = 0.0;
        self.particles.each_ref().map(|particle| {
            current_sum += particle.weight;
            current_sum
        })
    }

    fn get_slices(&mut self) -> [f64; PARTICLE_AMOUNT] {
        //for stochastic universal sampling
        let total = self.particles.iter().fold(0.0, |weight_sum, p| p.weight + weight_sum);
        let stride = total / PARTICLE_AMOUNT as f64;
        let offset = Uniform::new(0.0, stride).unwrap().sample(&mut self.rng);  

        array::from_fn(|k| offset + k as f64 * stride) 
    }

    pub fn resample(&mut self) {
        let cumu_weight_list = self.get_cumu_weight_list();
        let slices = self.get_slices();
        let mut new_particles = [Particle::default(); PARTICLE_AMOUNT];
        
        let mut cumu_weight_list_index: usize = 0;
        let mut new_particle_index: usize = 0;

        for slice in slices {
            while slice > cumu_weight_list[cumu_weight_list_index] {
                cumu_weight_list_index += 1;
            }

            let chosen_particle = self.particles[cumu_weight_list_index];
            new_particles[new_particle_index] = chosen_particle;

            new_particle_index += 1;
        }
        self.particles = new_particles;
    }

    pub fn tick(&mut self, pose_gain: Pose, robot_heading: Angle) {
        //Ticks MCL and updates average pose
        self.lidar.update_distance_readings();
        self.lidar.update_offsets(robot_heading);

        if !self.lidar.is_all_invalid() {
            self.update_particles(pose_gain, robot_heading);
            self.resample();
        }
        else {
            for particle in &mut self.particles {
                particle.update_pos(pose_gain.x, pose_gain.y);
            }
        }

        let x_average = self.particles.each_ref().iter().fold(0.0, |total, &particle| {total + particle.x}) / (PARTICLE_AMOUNT as f64);
        let y_average = self.particles.each_ref().iter().fold(0.0, |total, &particle| {total + particle.y}) / (PARTICLE_AMOUNT as f64);

        self.average_pose = Pose::new(x_average, y_average, robot_heading);
    }
}