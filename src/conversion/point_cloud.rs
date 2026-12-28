use anyhow::{Result, bail};
use common::{Point3D, PointCloudFilter, TimedPoint, TimedPointCloud, Timestamp};
use rosrust_msg::sensor_msgs::{PointCloud2, PointField};
use rosrust_msg::std_msgs::Header;
use terrain::analysis::TerrainFeatureMap;

use crate::conversion::{core_to_ros_time, time_to_seconds};

const MIN_TIMED_POINT_BYTES: usize = 27;
const POINT_FIELD_FLOAT32: u8 = 7;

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

fn field_offset_f32(fields: &[PointField], name: &str, default_offset: usize) -> usize {
    fields
        .iter()
        .find(|f| f.name == name && f.datatype == POINT_FIELD_FLOAT32)
        .map(|f| f.offset as usize)
        .unwrap_or(default_offset)
}

/// ROS 1 `sensor_msgs/PointCloud2` -> `Vec<Point3D>`（仅解析 x/y/z）
pub fn parse_xyz(msg: &PointCloud2) -> Vec<Point3D> {
    let step = msg.point_step as usize;
    if step < 12 {
        return Vec::new();
    }

    let x_off = field_offset_f32(&msg.fields, "x", 0);
    let y_off = field_offset_f32(&msg.fields, "y", 4);
    let z_off = field_offset_f32(&msg.fields, "z", 8);

    let max_off = x_off.max(y_off).max(z_off);
    if max_off + 4 > step {
        return Vec::new();
    }

    let mut points = Vec::with_capacity(msg.data.len() / step);
    for p in msg.data.chunks_exact(step) {
        let x = read_f32_le(&p[x_off..x_off + 4]);
        let y = read_f32_le(&p[y_off..y_off + 4]);
        let z = read_f32_le(&p[z_off..z_off + 4]);
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            continue;
        }
        points.push(Point3D { x, y, z });
    }

    points
}

/// `&[[f32; 3]]` -> ROS 1 `sensor_msgs/PointCloud2`（紧致 XYZ `FLOAT32` 布局）
pub fn build_pointcloud2(
    points: &[[f32; 3]],
    frame_id: &str,
    seq: u32,
    ts: Timestamp,
) -> PointCloud2 {
    let point_step = 12u32;
    let mut data = Vec::with_capacity(points.len() * point_step as usize);
    for &[x, y, z] in points {
        data.extend_from_slice(&x.to_le_bytes());
        data.extend_from_slice(&y.to_le_bytes());
        data.extend_from_slice(&z.to_le_bytes());
    }

    let width = points.len() as u32;
    PointCloud2 {
        header: Header {
            seq,
            stamp: core_to_ros_time(ts),
            frame_id: frame_id.to_string(),
        },
        height: 1,
        width,
        fields: vec![
            PointField {
                name: "x".to_string(),
                offset: 0,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "y".to_string(),
                offset: 4,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "z".to_string(),
                offset: 8,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
        ],
        is_bigendian: false,
        point_step,
        row_step: width * point_step,
        data,
        is_dense: true,
    }
}

/// `terrain::analysis::TerrainFeatureMap` -> ROS 1 `sensor_msgs/PointCloud2`
///
/// 布局：`x, y, z, slope, roughness, step_height`（均为 `FLOAT32`，`point_step = 24`）
pub fn build_terrain_features_cloud(features: &TerrainFeatureMap, frame_id: &str) -> PointCloud2 {
    let point_step = 24u32;
    let mut data = Vec::new();
    let mut count = 0u32;

    if features.resolution.is_finite() && features.resolution > 0.0 {
        let res = features.resolution;
        for j in 0..features.size_y {
            let y = (features.origin_cell_y as f32 + j as f32 + 0.5) * res;
            for i in 0..features.size_x {
                let idx = features.idx(i, j);
                let Some(cell) = features.cells.get(idx) else {
                    continue;
                };
                if !cell.valid {
                    continue;
                }
                let x = (features.origin_cell_x as f32 + i as f32 + 0.5) * res;
                let z = 0.0f32;
                data.extend_from_slice(&x.to_le_bytes());
                data.extend_from_slice(&y.to_le_bytes());
                data.extend_from_slice(&z.to_le_bytes());
                data.extend_from_slice(&cell.slope.to_le_bytes());
                data.extend_from_slice(&cell.roughness.to_le_bytes());
                data.extend_from_slice(&cell.step_height.to_le_bytes());
                count += 1;
            }
        }
    }

    PointCloud2 {
        header: Header {
            seq: 0,
            stamp: core_to_ros_time(features.timestamp),
            frame_id: frame_id.to_string(),
        },
        height: 1,
        width: count,
        fields: vec![
            PointField {
                name: "x".to_string(),
                offset: 0,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "y".to_string(),
                offset: 4,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "z".to_string(),
                offset: 8,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "slope".to_string(),
                offset: 12,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "roughness".to_string(),
                offset: 16,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "step_height".to_string(),
                offset: 20,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
        ],
        is_bigendian: false,
        point_step,
        row_step: count * point_step,
        data,
        is_dense: true,
    }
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

/// `&[[f32; 4]]` -> ROS 1 `sensor_msgs/PointCloud2`（标准 RViz 兼容 XYZI `FLOAT32` 布局，`point_step = 16`）
pub fn build_pointcloud2_xyzi(
    points: &[[f32; 4]],
    frame_id: &str,
    seq: u32,
    ts: Timestamp,
) -> PointCloud2 {
    let point_step = 16u32;
    let mut data = Vec::with_capacity(points.len() * point_step as usize);
    for &[x, y, z, intensity] in points {
        data.extend_from_slice(&x.to_le_bytes());
        data.extend_from_slice(&y.to_le_bytes());
        data.extend_from_slice(&z.to_le_bytes());
        data.extend_from_slice(&intensity.to_le_bytes());
    }

    let width = points.len() as u32;
    PointCloud2 {
        header: Header {
            seq,
            stamp: core_to_ros_time(ts),
            frame_id: frame_id.to_string(),
        },
        height: 1,
        width,
        fields: vec![
            PointField {
                name: "x".to_string(),
                offset: 0,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "y".to_string(),
                offset: 4,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "z".to_string(),
                offset: 8,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
            PointField {
                name: "intensity".to_string(),
                offset: 12,
                datatype: POINT_FIELD_FLOAT32,
                count: 1,
            },
        ],
        is_bigendian: false,
        point_step,
        row_step: width * point_step,
        data,
        is_dense: true,
    }
}
