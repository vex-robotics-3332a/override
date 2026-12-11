use alloc::boxed::Box;
use alloc::format;
use core::future::Future;
use core::pin::Pin;
use core::time::Duration;
use std::time::Instant;
use vexide::controller::{Controller, ControllerState};

use crate::autos;
use crate::robot::Robot;

pub type LocalBoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + 'a>>;

pub type AutoFn = for<'a> fn(&'a mut Robot) -> LocalBoxFuture<'a, ()>;

pub struct AutoRoutine {
    pub name: &'static str,
    pub run: AutoFn,    
}

// Closures can't express the higher-ranked lifetime on the boxed future, so each routine needs a named wrapper.
// fn left_3(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
//     Box::pin(autos::left_3::run(robot))
// }

// fn right_3(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
//     Box::pin(autos::right_3::run(robot))
// }

// fn left_1(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
//     Box::pin(autos::left_1::run(robot))
// }

// fn right_1(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
//     Box::pin(autos::right_1::run(robot))
// }
fn test(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
        Box::pin(autos::test::run(robot))
}

fn skills(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::skills::run(robot))
}

fn driver_4(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::driver_4::run(robot))
}

fn driver_2(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::driver_2::run(robot))
}

fn driver_3(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::driver_3::run(robot))
}

fn far_4(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::far_4::run(robot))
}

fn far_3(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::far_3::run(robot))
}

fn far_1p2p(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::far_1p2p::run(robot))
}

fn test3(robot: &mut Robot) -> LocalBoxFuture<'_, ()> {
    Box::pin(autos::test3::run(robot))
}

pub const AUTOS: &[AutoRoutine] = &[
    AutoRoutine { name: "Test3", run: test3 },
    AutoRoutine { name: "far_1p2p", run: far_1p2p },
    AutoRoutine { name: "Skills", run: skills },
    AutoRoutine { name: "far_3", run: far_3 },
    AutoRoutine { name: "driver_2", run: driver_2 },
    AutoRoutine { name: "driver_4", run: driver_4 },
    AutoRoutine { name: "far_4", run: far_4 },
    AutoRoutine { name: "driver_3", run: driver_3 },
];

pub struct AutoSelector {
    routines: &'static [AutoRoutine],
    index: usize,
    /// "Red" or "Blue", matching the names `Toggle::get_color` returns.
    alliance: &'static str,
    auto_dirty: bool,
    alliance_dirty: bool,
    screen_cleared: bool,
    last_write: Option<Instant>,
}

impl AutoSelector {
    /// The controller silently drops screen writes sent closer together than ~50ms.
    const WRITE_INTERVAL: Duration = Duration::from_millis(60);

    pub fn new(routines: &'static [AutoRoutine]) -> Self {
        assert!(!routines.is_empty(), "AutoSelector needs at least one routine");
        Self {
            routines,
            index: 0,
            alliance: "Red",
            auto_dirty: true,
            alliance_dirty: true,
            screen_cleared: false,
            last_write: None,
        }
    }

    pub fn selected(&self) -> &'static AutoRoutine {
        &self.routines[self.index]
    }

    pub fn alliance(&self) -> &'static str {
        self.alliance
    }

    pub fn toggle_alliance(&mut self) {
        self.alliance = if self.alliance == "Red" { "Blue" } else { "Red" };
        self.alliance_dirty = true;
    }

    pub fn next(&mut self) {
        self.index = (self.index + 1) % self.routines.len();
        self.auto_dirty = true;
    }

    pub fn prev(&mut self) {
        self.index = (self.index + self.routines.len() - 1) % self.routines.len();
        self.auto_dirty = true;
    }

    pub fn select(&mut self, name: &str) -> bool {
        match self.routines.iter().position(|routine| routine.name == name) {
            Some(index) => {
                self.index = index;
                self.auto_dirty = true;
                true
            }
            None => false,
        }
    }

    /// Left/right arrows cycle the selection, up swaps alliance.
    pub fn tick(&mut self, state: &ControllerState) {
        if state.button_left.is_now_pressed() {
            self.prev();
        }
        if state.button_right.is_now_pressed() {
            self.next();
        }
        if state.button_up.is_now_pressed() {
            self.toggle_alliance();
        }
    }

    /// Draws at most one changed line. Call this only while disabled: `vexControllerTextSet` blocks
    /// the CPU until the controller answers, and a slow link holds that for a few seconds.
    pub fn draw(&mut self, controller: &mut Controller) {
        if self.screen_cleared && !self.auto_dirty && !self.alliance_dirty {
            return;
        }
        if self.last_write.is_some_and(|last| last.elapsed() < Self::WRITE_INTERVAL) {
            return;
        }
        self.last_write = Some(Instant::now());

        let wrote = if !self.screen_cleared {
            controller.try_clear_screen().is_ok()
        } else if self.auto_dirty {
            let line = Self::padded(format!("Auto: {}", self.selected().name));
            controller.try_set_text(line, 1, 1).is_ok()
        } else if self.alliance_dirty {
            let line = Self::padded(format!("Alliance: {}", self.alliance));
            controller.try_set_text(line, 2, 1).is_ok()
        } else {
            false
        };

        if !wrote {
            return;
        }
        if !self.screen_cleared {
            self.screen_cleared = true;
        } else if self.auto_dirty {
            self.auto_dirty = false;
        } else {
            self.alliance_dirty = false;
        }
    }

    /// Padded so a shorter string overwrites a longer one.
    /// `try_set_text` addresses the cell it is given, so column 1 is the second cell and the line is one shorter than the display.
    fn padded(mut line: String) -> String {
        let width = Controller::MAX_COLUMNS - 1;
        line.truncate(width);
        format!("{line:<width$}", width = width)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vexide::controller::ControllerId;

    #[test]
    fn tick_returns_when_the_screen_write_is_rejected() {
        let mut selector = AutoSelector::new(AUTOS);
        let mut controller = unsafe { Controller::new(ControllerId::Primary) };
        let state = ControllerState::default();

        let start = Instant::now();
        for _ in 0..200 {
            selector.tick(&state);
            selector.draw(&mut controller);
        }

        assert!(start.elapsed() < Duration::from_millis(500));
        assert!(!selector.screen_cleared);
        assert!(selector.auto_dirty);
        assert!(selector.alliance_dirty);
    }
}
