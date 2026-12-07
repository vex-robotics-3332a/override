use alloc::collections::BTreeMap;
use alloc::rc::{Rc, Weak};
use core::cell::{Cell, RefCell};
use std::fmt::{Display, Write as FmtWrite};
use std::fs::File;
use std::io::Write;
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
    path: String,
    /// Header plus every row accepted since the last successful flush.
    pending: String,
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
    /// Remembers `path` and its CSV header. The card is not touched until [`TelemetryFile::flush_all`].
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

    /// Writes every buffered file to the card and flushes it.
    /// This is the only card access. Call it when a stall is acceptable.
    pub fn flush_all() {
        FILES.with(|files| {
            files.borrow_mut().retain(|state| {
                let Some(state) = state.upgrade() else {
                    return false;
                };
                let Some(mut state) = state.try_lock() else {
                    return true;
                };
                if state.pending.is_empty() {
                    return true;
                }

                if state.file.is_none() {
                    let path = state.path.clone();
                    state.file = File::create(path).ok();
                }
                let pending = core::mem::take(&mut state.pending);
                let written = state
                    .file
                    .as_mut()
                    .is_some_and(|file| file.write_all(pending.as_bytes()).is_ok());
                if written {
                    if let Some(file) = state.file.as_mut() {
                        file.flush().ok();
                    }
                } else {
                    state.pending = pending;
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
        let mut pending = String::new();
        if telemetry_enabled() && !header.is_empty() {
            for (i, col) in header.iter().enumerate() {
                if i > 0 {
                    pending.push(',');
                }
                pending.push_str(col);
            }
            pending.push('\n');
            if !account(pending.len()) {
                pending.clear();
            }
        }

        let state = Rc::new(Mutex::new(TelemetryState {
            path,
            pending,
            file: None,
        }));
        FILES.with(|files| files.borrow_mut().push(Rc::downgrade(&state)));

        Self { state }
    }

    /// Appends one CSV row to the in-memory buffer. Nothing is written to the card.
    pub fn write<T: Display>(&self, contents: Vec<T>) {
        if !telemetry_enabled() {
            return;
        }

        let mut line = String::new();
        for (i, data) in contents.iter().enumerate() {
            if i > 0 {
                line.push(',');
            }
            FmtWrite::write_fmt(&mut line, format_args!("{}", data)).ok();
        }
        line.push('\n');

        if !account(line.len()) {
            return;
        }

        let Some(mut state) = self.state.try_lock() else {
            refund(line.len());
            return;
        };
        state.pending.push_str(&line);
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
