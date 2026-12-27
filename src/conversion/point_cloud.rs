use anyhow::{Context, Result, bail};
use common::{TimedPoint, TimedPointCloud, Timestamp};
use rosrust_msg::sensor_msgs::{PointCloud2, PointField};

use crate::conversion::ros_time_to_core;

const POINT_FIELD_UINT8: u8 = 2;
const POINT_FIELD_UINT16: u8 = 4;
const POINT_FIELD_UINT32: u8 = 6;
const POINT_FIELD_FLOAT32: u8 = 7;
const POINT_FIELD_FLOAT64: u8 = 8;

#[derive(Clone, Copy)]
struct FieldInfo {
    offset: usize,
    datatype: u8,
}

#[derive(Clone, Copy)]
enum TimeFieldUnit {
    Nanoseconds,
    Seconds,
}

#[derive(Clone, Copy)]
struct TimeFieldInfo {
    field: FieldInfo,
    unit: TimeFieldUnit,
}

fn find_field(fields: &[PointField], name: &str) -> Option<FieldInfo> {
    fields.iter().find(|f| f.name == name).map(|f| FieldInfo {
        offset: f.offset as usize,
        datatype: f.datatype,
    })
}

fn find_time_field(fields: &[PointField]) -> Option<TimeFieldInfo> {
    if let Some(field) = find_field(fields, "offset_time") {
        let unit = match field.datatype {
            POINT_FIELD_UINT32 => TimeFieldUnit::Nanoseconds,
            POINT_FIELD_FLOAT32 | POINT_FIELD_FLOAT64 => TimeFieldUnit::Nanoseconds,
            _ => return None,
        };
        return Some(TimeFieldInfo { field, unit });
    }

    for name in ["time", "t"] {
        if let Some(field) = find_field(fields, name) {
            let unit = match field.datatype {
                POINT_FIELD_UINT32 => TimeFieldUnit::Nanoseconds,
                POINT_FIELD_FLOAT32 | POINT_FIELD_FLOAT64 => TimeFieldUnit::Seconds,
                _ => return None,
            };
            return Some(TimeFieldInfo { field, unit });
        }
    }

    None
}

fn read_f32(point: &[u8], offset: usize, big_endian: bool) -> Option<f32> {
    let bytes: [u8; 4] = point.get(offset..offset + 4)?.try_into().ok()?;
    Some(if big_endian {
        f32::from_be_bytes(bytes)
    } else {
        f32::from_le_bytes(bytes)
    })
}

fn read_f64(point: &[u8], offset: usize, big_endian: bool) -> Option<f64> {
    let bytes: [u8; 8] = point.get(offset..offset + 8)?.try_into().ok()?;
    Some(if big_endian {
        f64::from_be_bytes(bytes)
    } else {
        f64::from_le_bytes(bytes)
    })
}

fn read_u16(point: &[u8], offset: usize, big_endian: bool) -> Option<u16> {
    let bytes: [u8; 2] = point.get(offset..offset + 2)?.try_into().ok()?;
    Some(if big_endian {
        u16::from_be_bytes(bytes)
    } else {
        u16::from_le_bytes(bytes)
    })
}

fn read_u32(point: &[u8], offset: usize, big_endian: bool) -> Option<u32> {
    let bytes: [u8; 4] = point.get(offset..offset + 4)?.try_into().ok()?;
    Some(if big_endian {
        u32::from_be_bytes(bytes)
    } else {
        u32::from_le_bytes(bytes)
    })
}

fn read_intensity(point: &[u8], field: Option<FieldInfo>, big_endian: bool) -> f32 {
    let Some(field) = field else {
        return 0.0;
    };

    match field.datatype {
        POINT_FIELD_FLOAT32 => read_f32(point, field.offset, big_endian).unwrap_or(0.0),
        POINT_FIELD_UINT8 => point.get(field.offset).copied().unwrap_or(0) as f32,
        POINT_FIELD_UINT16 => read_u16(point, field.offset, big_endian).unwrap_or(0) as f32,
        _ => 0.0,
    }
}

fn read_offset_ns(point: &[u8], time_field: Option<TimeFieldInfo>, big_endian: bool) -> i64 {
    let Some(tf) = time_field else {
        return 0;
    };

    match tf.field.datatype {
        POINT_FIELD_UINT32 => read_u32(point, tf.field.offset, big_endian).unwrap_or(0) as i64,
        POINT_FIELD_FLOAT32 => {
            let v = read_f32(point, tf.field.offset, big_endian).unwrap_or(0.0) as f64;
            if !v.is_finite() {
                return 0;
            }
            match tf.unit {
                TimeFieldUnit::Nanoseconds => v.round() as i64,
                TimeFieldUnit::Seconds => (v * 1e9).round() as i64,
            }
        }
        POINT_FIELD_FLOAT64 => {
            let v = read_f64(point, tf.field.offset, big_endian).unwrap_or(0.0);
            if !v.is_finite() {
                return 0;
            }
            match tf.unit {
                TimeFieldUnit::Nanoseconds => v.round() as i64,
                TimeFieldUnit::Seconds => (v * 1e9).round() as i64,
            }
        }
        _ => 0,
    }
}

fn add_offset_ns(base: Timestamp, offset_ns: i64) -> Timestamp {
    let total_ns = base.to_nanos() + offset_ns as i128;
    let sec = total_ns.div_euclid(1_000_000_000) as i64;
    let nanosec = total_ns.rem_euclid(1_000_000_000) as u32;
    Timestamp::new(sec, nanosec)
}

/// ROS 1 `sensor_msgs/PointCloud2` -> `common::TimedPointCloud`
pub fn ros1_pointcloud2_to_timed_cloud(msg: &PointCloud2) -> Result<TimedPointCloud> {
    let point_step = msg.point_step as usize;
    if point_step == 0 {
        bail!("PointCloud2 point_step is 0");
    }

    let x_field = find_field(&msg.fields, "x").context("PointCloud2 missing 'x' field")?;
    let y_field = find_field(&msg.fields, "y").context("PointCloud2 missing 'y' field")?;
    let z_field = find_field(&msg.fields, "z").context("PointCloud2 missing 'z' field")?;

    for (name, field) in [("x", x_field), ("y", y_field), ("z", z_field)] {
        if field.datatype != POINT_FIELD_FLOAT32 {
            bail!(
                "PointCloud2 field '{name}' must be FLOAT32 (got datatype={})",
                field.datatype
            );
        }
    }

    let intensity_field = find_field(&msg.fields, "intensity");
    let time_field = find_time_field(&msg.fields);

    let total_points = (msg.width as usize)
        .checked_mul(msg.height as usize)
        .context("PointCloud2 dimensions overflow")?;
    let max_points_in_data = msg.data.len() / point_step;
    let num_points = total_points.min(max_points_in_data);

    let big_endian = msg.is_bigendian;
    let mut points = Vec::with_capacity(num_points);
    let mut max_offset_ns: i64 = 0;

    for idx in 0..num_points {
        let start = idx * point_step;
        let Some(slice) = msg.data.get(start..start + point_step) else {
            break;
        };

        let Some(x) = read_f32(slice, x_field.offset, big_endian) else {
            continue;
        };
        let Some(y) = read_f32(slice, y_field.offset, big_endian) else {
            continue;
        };
        let Some(z) = read_f32(slice, z_field.offset, big_endian) else {
            continue;
        };

        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            continue;
        }

        let intensity = read_intensity(slice, intensity_field, big_endian);
        let offset_ns = read_offset_ns(slice, time_field, big_endian);

        if offset_ns > max_offset_ns {
            max_offset_ns = offset_ns;
        }

        points.push(TimedPoint {
            x,
            y,
            z,
            intensity,
            offset_ns,
        });
    }

    let start_stamp = ros_time_to_core(msg.header.stamp);
    let end_stamp = add_offset_ns(start_stamp, max_offset_ns.max(0));

    Ok(TimedPointCloud {
        points,
        start_stamp,
        end_stamp,
    })
}
