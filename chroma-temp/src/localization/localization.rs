use vexide::{prelude::*};
use alloc::rc::Rc;
use std::cell::Cell;
use std::time::Instant;
use vexide::sync::Mutex;
use vexide::math::Angle;
use super::mcl::MCL;
use super::odometry::{Odometry};
use crate::{SLEEP_INTERVAL, helpers::{CartesianVector, Pose}, telemetry};
use crate::telemetry::*;

pub struct Localization {
    pub odometry: Odometry,
    pub imu: Rc<Mutex<InertialSensor>>,
    //expandable later for distance sensors etc.
    pub pose: Rc<Mutex<Pose>>, 
    pub cancel_odometry_tick: Rc<Cell<bool>>,
    pub mcl: MCL<500>,

    previous_heading: Angle
}

impl Localization {
    pub fn new(odometry: Odometry, imu: InertialSensor, mcl: MCL<500>) -> Self {
        Self {
            odometry,
            imu: Rc::new(Mutex::new(imu)),
            pose: Rc::new(Mutex::new(Pose::new(0.0, 0.0, Angle::ZERO))),
            previous_heading: Angle::from_degrees(0.0),
            cancel_odometry_tick: Rc::new(Cell::new(false)),
            mcl,
        }
    }

    pub fn set_pose(&mut self, pose: Pose) {
        // pose uses CCW+, IMU heading() is CW+, and run_tick reads -imu.heading().
        self.imu.try_lock().expect("IMU locked while setting pose").set_heading(-pose.heading).ok();
        self.cancel_odometry_tick.set(true);
        self.previous_heading = pose.heading;
        self.relocate(pose);
    }

    /// Moves the published pose and the particle cloud together.
    pub fn relocate(&mut self, pose: Pose) {
        *self.pose.try_lock().expect("Pose locked while setting pose") = pose;
        self.mcl.initalize(pose);
    }


    pub fn run_tick(&mut self) {
        let mut pose = self.pose.try_lock().expect("Pose locked while changing!");
        // imu is clockwise+ instead of counterclockwise+ so we need to invert it
        let current_heading = -self.imu.try_lock().expect("IMU locked while updating pose").heading().unwrap_or_default();
        
        if !self.cancel_odometry_tick.get() {
            let odometry_update = self.odometry.update(self.previous_heading, current_heading);
            let pose_gain = Pose::new(odometry_update.x, odometry_update.y, Angle::ZERO);
            let start = Instant::now();
            self.mcl.tick(pose_gain, current_heading);    
            telemetry!("mcl_performance.txt", start.elapsed().as_millis());  
            *pose = self.mcl.average_pose;
        }
        else {
            self.cancel_odometry_tick.set(false);
        }
        self.previous_heading = current_heading;
        drop(pose);
    }
}