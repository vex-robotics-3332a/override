use alloc::rc::Rc;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::time::Instant;
use vexide::sync::Mutex;
use vexide::math::Angle;
use super::imu::Imu;
use super::mcl::MCL;
use super::odometry::{Odometry};
use crate::{SLEEP_INTERVAL, helpers::{CartesianVector, Pose}, telemetry};
use crate::telemetry::*;

/// One motion step passed into MCL. `x` and `y` are the global odometry delta, in inches.
#[derive(Clone, Copy)]
pub struct OdometryDelta {
    pub x: f64,
    pub y: f64,
    pub heading: f64,
}

const ODOMETRY_LOG_CAP: usize = 32;

pub struct Localization {
    pub odometry: Odometry,
    pub imu: Rc<Mutex<Imu>>,
    //expandable later for distance sensors etc.
    pub pose: Rc<Mutex<Pose>>, 
    pub cancel_odometry_tick: Rc<Cell<bool>>,
    pub mcl: MCL<500>,
    /// Deltas already applied to MCL, newest at the back. The log task drains this.
    pub odometry_deltas: Rc<RefCell<VecDeque<OdometryDelta>>>,

    previous_heading: Angle
}

impl Localization {
    pub fn new(odometry: Odometry, imu: Imu, mcl: MCL<500>) -> Self {
        Self {
            odometry,
            imu: Rc::new(Mutex::new(imu)),
            pose: Rc::new(Mutex::new(Pose::new(0.0, 0.0, Angle::ZERO))),
            previous_heading: Angle::from_degrees(0.0),
            cancel_odometry_tick: Rc::new(Cell::new(false)),
            mcl,
            odometry_deltas: Rc::new(RefCell::new(VecDeque::new())),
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
        let Some(mut pose) = self.pose.try_lock() else { return };
        // imu is clockwise+ instead of counterclockwise+ so we need to invert it
        let current_heading = {
            let Some(imu) = self.imu.try_lock() else { return };
            -imu.heading().unwrap_or_default()
        };
        if !current_heading.as_radians().is_finite() {
            return;
        }
        
        if !self.cancel_odometry_tick.get() {
            let odometry_update = self.odometry.update(self.previous_heading, current_heading);
            let pose_gain = Pose::new(odometry_update.x, odometry_update.y, Angle::ZERO);
            let start = Instant::now();
            self.mcl.tick(pose_gain, current_heading);
            telemetry!("mcl_performance.txt", start.elapsed().as_millis());
            *pose = self.mcl.average_pose;
            
            //ODIH DELTAS LOGGING
            self.record_delta(pose_gain.x, pose_gain.y, current_heading);
        }
        else {
            self.cancel_odometry_tick.set(false);

            //ODIH DELTAS LOGGING
            self.record_delta(0.0, 0.0, current_heading);
        }
        self.previous_heading = current_heading;
        drop(pose);
    }

    //ODIH DELTAS LOGGING

    fn record_delta(&self, x: f64, y: f64, heading: Angle) {
        let mut deltas = self.odometry_deltas.borrow_mut();
        deltas.push_back(OdometryDelta { x, y, heading: heading.as_degrees() });
        if deltas.len() > ODOMETRY_LOG_CAP {
            deltas.pop_front();
        }
    }
}