use anyhow::{Result, bail};
use common::{PointCloudFilter, TimedPoint, TimedPointCloud, Timestamp};
use rosrust_msg::sensor_msgs::PointCloud2;

use crate::conversion::time_to_seconds;

const MIN_TIMED_POINT_BYTES: usize = 27;

#[inline]
fn read_f32_le(bytes: &[u8]) -> f32 {
    f32::from_le_bytes(bytes.try_into().expect("slice length checked to 4 bytes"))
}

#[inline]
fn read_f64_le(bytes: &[u8]) -> f64 {
    f64::from_le_bytes(bytes.try_into().expect("slice length checked to 8 bytes"))
}

fn seconds_to_timestamp(seconds: f64) -> Timestamp {
    if !seconds.is_finite() {
        return Timestamp::default();
    }
    let total_ns = (seconds * 1_000_000_000.0).round() as i128;
    let sec = total_ns.div_euclid(1_000_000_000) as i64;
    let nanosec = total_ns.rem_euclid(1_000_000_000) as u32;
    Timestamp::new(sec, nanosec)
}

/// ROS 1 `sensor_msgs/PointCloud2` -> `common::TimedPointCloud`
///
/// 二进制点布局（Little-Endian）：
/// - `x`: `p[0..4]` (`f32`)
/// - `y`: `p[4..8]` (`f32`)
/// - `z`: `p[8..12]` (`f32`)
/// - `intensity`: `p[12..16]` (`f32`)
/// - `timestamp`: `p[19..27]` (`f64`，绝对秒时间戳)
pub fn ros1_pointcloud2_to_timed_cloud(
    msg: &PointCloud2,
    filter: Option<&PointCloudFilter>,
) -> Result<TimedPointCloud> {
    let step = msg.point_step as usize;
    if step == 0 {
        bail!("PointCloud2 point_step is 0");
    }
    if step < MIN_TIMED_POINT_BYTES {
        bail!(
            "PointCloud2 point_step too small for timed layout: expected >= {MIN_TIMED_POINT_BYTES}, got {step}"
        );
    }

    let chunks = msg.data.chunks_exact(step);
    let mut points = Vec::with_capacity(chunks.len());
    let mut cloud_start_time: Option<f64> = None;
    let mut cloud_end_time: Option<f64> = None;

    for p in chunks {
        if p.len() < MIN_TIMED_POINT_BYTES {
            continue;
        }

        let timestamp = read_f64_le(&p[19..27]);
        if !timestamp.is_finite() {
            continue;
        }

        let start = *cloud_start_time.get_or_insert(timestamp);
        cloud_end_time = Some(timestamp);

        let x = read_f32_le(&p[0..4]);
        let y = read_f32_le(&p[4..8]);
        let z = read_f32_le(&p[8..12]);
        let intensity = read_f32_le(&p[12..16]);

        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !intensity.is_finite() {
            continue;
        }

        if let Some(f) = filter
            && f.is_excluded(x, y, z)
        {
            continue;
        }

        let offset_ns = ((timestamp - start) * 1_000_000_000.0).round() as i64;
        points.push(TimedPoint {
            x,
            y,
            z,
            intensity,
            offset_ns,
        });
    }

    let fallback_sec = time_to_seconds(&msg.header.stamp);
    let start_sec = cloud_start_time.unwrap_or(fallback_sec);
    let end_sec = cloud_end_time.unwrap_or(start_sec);

    Ok(TimedPointCloud {
        points,
        start_stamp: seconds_to_timestamp(start_sec),
        end_stamp: seconds_to_timestamp(end_sec),
    })
}
