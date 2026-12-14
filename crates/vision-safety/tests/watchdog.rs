//! The watchdog expires exactly after its timeout.

mod common;

use std::time::Duration;

use proptest::prelude::*;
use vision_safety::{JOG_HEARTBEAT, TARGET_TIMEOUT, Watchdog};
use vision_types::SessionTime;

#[test]
fn invariant_4_numbers() {
    assert_eq!(JOG_HEARTBEAT, Duration::from_millis(250));
    assert_eq!(TARGET_TIMEOUT, Duration::from_millis(100));
}

#[test]
fn expires_one_nanosecond_after_the_timeout() {
    let w = Watchdog::new(TARGET_TIMEOUT, SessionTime(1_000));
    assert!(!w.expired(SessionTime(1_000)));
    assert!(!w.expired(SessionTime(1_000 + 100_000_000)));
    assert!(w.expired(SessionTime(1_000 + 100_000_001)));
}

#[test]
fn feeding_restarts_it_and_stale_feeds_are_ignored() {
    let mut w = Watchdog::new(JOG_HEARTBEAT, SessionTime(0));
    w.feed(SessionTime(200_000_000));
    assert!(!w.expired(SessionTime(450_000_000)));
    w.feed(SessionTime(100_000_000)); // older: ignored
    assert_eq!(w.last_feed(), SessionTime(200_000_000));
    assert!(w.expired(SessionTime(450_000_001)));
}

#[test]
fn a_time_before_the_last_feed_counts_as_expired() {
    let w = Watchdog::new(JOG_HEARTBEAT, SessionTime(5_000));
    assert!(w.expired(SessionTime(4_999)));
}

proptest! {
    #![proptest_config(common::cases(2000))]

    #[test]
    fn expired_iff_older_than_the_timeout(
        timeout_ns in 0u64..10_000_000_000,
        start in 0u64..u64::MAX / 4,
        feeds in prop::collection::vec(0u64..u64::MAX / 4, 0..20),
        t in 0u64..u64::MAX / 2,
    ) {
        let mut w = Watchdog::new(Duration::from_nanos(timeout_ns), SessionTime(start));
        for &f in &feeds {
            w.feed(SessionTime(f));
        }
        let last = feeds.iter().copied().fold(start, u64::max);
        prop_assert_eq!(w.last_feed(), SessionTime(last));
        let expected = t < last || t - last > timeout_ns;
        prop_assert_eq!(w.expired(SessionTime(t)), expected);
        prop_assert!(!w.expired(SessionTime(last + timeout_ns)));
        prop_assert!(w.expired(SessionTime(last + timeout_ns + 1)));
    }
}
