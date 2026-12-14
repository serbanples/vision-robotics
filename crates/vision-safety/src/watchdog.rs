//! A watchdog with time passed in: it expires when it has not been fed for longer than its timeout.

use std::time::Duration;

use vision_types::SessionTime;

/// A jog stops after this long without a heartbeat (invariant 4).
pub const JOG_HEARTBEAT: Duration = Duration::from_millis(250);
/// With no fresh target for this long, the arm decelerates and stops (invariant 4).
pub const TARGET_TIMEOUT: Duration = Duration::from_millis(100);

/// Expires when more than `timeout` has passed since the last feed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Watchdog {
    timeout: Duration,
    last: SessionTime,
}

impl Watchdog {
    /// A watchdog fed at `now`.
    pub const fn new(timeout: Duration, now: SessionTime) -> Self {
        Self { timeout, last: now }
    }

    /// The timeout.
    pub const fn timeout(&self) -> Duration {
        self.timeout
    }

    /// The latest feed time.
    pub const fn last_feed(&self) -> SessionTime {
        self.last
    }

    /// Feeds it at `t`. A `t` older than the last feed is ignored.
    pub fn feed(&mut self, t: SessionTime) {
        if t.0 > self.last.0 {
            self.last = t;
        }
    }

    /// Whether more than the timeout has passed since the last feed: at exactly the timeout it has not expired, 1 ns
    /// later it has. A `t` before the last feed (a clock or session mix-up) counts as expired, the safe side.
    pub fn expired(&self, t: SessionTime) -> bool {
        match t.0.checked_sub(self.last.0) {
            None => true,
            Some(age) => u128::from(age) > self.timeout.as_nanos(),
        }
    }
}
