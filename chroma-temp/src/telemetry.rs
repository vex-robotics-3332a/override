use alloc::collections::BTreeMap;
use alloc::rc::{Rc, Weak};
use core::cell::{Cell, RefCell};
use core::fmt::Write as FmtWrite;
use std::fmt::Display;
use std::fs::File;
use std::io::Write;
use vexide::prelude::*;
use vexide::sync::Mutex;

const TELEMETRY_LIMIT_BYTES: usize = 40 * 1024 * 1024;

struct TelemetryBudget {
    enabled: Cell<bool>,
    bytes: Cell<usize>,
}

impl TelemetryBudget {
    const fn new() -> Self {
        Self {
            enabled: Cell::new(true),
            bytes: Cell::new(0),
        }
    }

    fn enabled(&self) -> bool {
        self.enabled.get()
    }

    /// Reserves `n` bytes. A line that would pass 40 MB is refused and telemetry is disabled.
    fn account(&self, n: usize) -> bool {
        if !self.enabled.get() {
            return false;
        }

        match self.bytes.get().checked_add(n) {
            Some(next) if next <= TELEMETRY_LIMIT_BYTES => {
                self.bytes.set(next);
                true
            }
            _ => {
                self.enabled.set(false);
                false
            }
        }
    }

    fn refund(&self, n: usize) {
        self.bytes.set(self.bytes.get().saturating_sub(n));
    }
}

struct TelemetryState {
    file: Option<File>,
}

#[derive(Clone)]
pub struct TelemetryFile {
    state: Rc<Mutex<TelemetryState>>,
}

thread_local! {
    /// Named files stay open for the whole program so every caller appends to the same file.
    static NAMED: RefCell<BTreeMap<String, TelemetryFile>> = RefCell::new(BTreeMap::new());
    static FILES: RefCell<Vec<Weak<Mutex<TelemetryState>>>> = RefCell::new(Vec::new());
    static BUDGET: TelemetryBudget = const { TelemetryBudget::new() };
}

fn telemetry_enabled() -> bool {
    BUDGET.with(TelemetryBudget::enabled)
}

fn account(n: usize) -> bool {
    BUDGET.with(|budget| budget.account(n))
}

fn refund(n: usize) {
    BUDGET.with(|budget| budget.refund(n));
}

impl TelemetryFile {
    /// Creates (or truncates) `path` with a CSV header and registers it so `telemetry!("path", ...)` appends to it.
    pub fn register(path: &str, columns: &[&str]) {
        let file = Self::new_csv(path, columns);
        NAMED.with(|named| named.borrow_mut().insert(path.to_string(), file));
    }

    /// Returns the registered file, creating a headerless one on first use.
    pub fn named(path: &str) -> TelemetryFile {
        NAMED.with(|named| {
            named
                .borrow_mut()
                .entry(path.to_string())
                .or_insert_with(|| Self::new_csv(path, &[]))
                .clone()
        })
    }

    /// Flushes every telemetry file. Call this when a stall is acceptable; nothing flushes on its own.
    pub fn flush_all() {
        FILES.with(|files| {
            files.borrow_mut().retain(|state| {
                let Some(state) = state.upgrade() else {
                    return false;
                };
                if let Some(mut state) = state.try_lock()
                    && let Some(file) = &mut state.file
                {
                    file.flush().ok();
                }
                true
            });
        });
    }

    pub fn new_csv(path: &str, columns: &[&str]) -> Self {
        Self::new(
            path.to_string(),
            columns.iter().map(|col| (*col).to_string()).collect(),
        )
    }

    pub fn new(path: String, header: Vec<String>) -> Self {
        let file = if telemetry_enabled() {
            let mut file = File::create(path).ok();

            if let Some(file) = &mut file {
                let mut line = String::new();
                for (i, col) in header.iter().enumerate() {
                    if i > 0 {
                        line.push(',');
                    }
                    line.push_str(col);
                }
                line.push('\n');

                if account(line.len()) && file.write_all(line.as_bytes()).is_err() {
                    refund(line.len());
                }
                file.flush().ok();
            }

            file
        } else {
            None
        };

        let state = Rc::new(Mutex::new(TelemetryState { file }));
        FILES.with(|files| files.borrow_mut().push(Rc::downgrade(&state)));

        Self { state }
    }

    /// Schedules a write on a background task and returns immediately.
    /// The row reaches the card when [`TelemetryFile::flush_all`] is called.
    pub fn write<T: Display + Send + 'static>(&self, contents: Vec<T>) {
        if !telemetry_enabled() {
            return;
        }

        let state = Rc::clone(&self.state);

        spawn(async move {
            if !telemetry_enabled() {
                return;
            }

            let mut line = String::new();
            for (i, data) in contents.iter().enumerate() {
                if i > 0 {
                    line.push(',');
                }
                write!(line, "{}", data).ok();
            }
            line.push('\n');

            if !account(line.len()) {
                return;
            }

            let Some(mut state) = state.try_lock() else {
                refund(line.len());
                return;
            };
            let Some(file) = &mut state.file else {
                refund(line.len());
                return;
            };

            if file.write_all(line.as_bytes()).is_err() {
                refund(line.len());
            }
        })
        .detach();
    }
}

/// Log one CSV row. Usage: `telemetry!(ct_e, time, error);` or `telemetry!("desired_pose.txt", time, x, y);`
#[macro_export]
macro_rules! telemetry {
    ($name:literal $(, $val:expr)* $(,)?) => {
        $crate::telemetry::TelemetryFile::named($name)
            .write(vec![$(::alloc::string::ToString::to_string(&$val)),*])
    };
    ($file:expr $(, $val:expr)* $(,)?) => {
        $file.write(vec![$(::alloc::string::ToString::to_string(&$val)),*])
    };
}
