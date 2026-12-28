use anyhow::{Context, Result};
use common::Timestamp;
use rosrust::Time;

/// ROS Time -> Timestamp
pub fn ros_time_to_core(t: Time) -> Timestamp {
    Timestamp::new(t.sec as i64, t.nsec)
}

/// common::Timestamp -> ROS 1 Time
pub fn core_to_ros_time(t: Timestamp) -> Time {
    Time {
        sec: t.sec.clamp(0, u32::MAX as i64) as u32,
        nsec: t.nanosec,
    }
}

/// seconds (f64) -> ROS 1 Time
pub fn time_from_seconds(seconds: f64) -> Result<Time> {
    if !seconds.is_finite() || seconds < 0.0 {
        anyhow::bail!("ROS 时间戳必须是有限的非负秒数: {seconds}");
    }

    let whole = seconds.floor();

    if whole > u32::MAX as f64 {
        anyhow::bail!("ROS 时间戳超出 rosrust::Time 范围");
    }

    let mut sec = whole as u32;
    let mut nsec = ((seconds - whole) * 1e9).round() as u32;

    if nsec >= 1_000_000_000 {
        sec = sec.checked_add(1).context("ROS 时间戳秒数溢出")?;
        nsec -= 1_000_000_000;
    }

    Ok(Time { sec, nsec })
}

/// ROS 1 Time -> seconds (f64)
pub fn time_to_seconds(t: &Time) -> f64 {
    t.sec as f64 + t.nsec as f64 * 1e-9
}
