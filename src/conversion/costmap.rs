use common::{CostMap, Timestamp};
use rosrust_msg::geometry_msgs::{Point, Pose, Quaternion};
use rosrust_msg::nav_msgs::{MapMetaData, OccupancyGrid};
use rosrust_msg::std_msgs::Header;

use crate::conversion::{core_to_ros_time, ros_time_to_core};

pub fn occupancy_grid_to_core(grid: &OccupancyGrid) -> Result<CostMap, String> {
    let width = grid.info.width as usize;
    let height = grid.info.height as usize;
    let resolution = grid.info.resolution;

    if width == 0 || height == 0 {
        return Err("OccupancyGrid has zero size".to_string());
    }

    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(format!("Invalid map resolution: {}", resolution));
    }

    let expected_len = width
        .checked_mul(height)
        .ok_or_else(|| "OccupancyGrid size overflow".to_string())?;

    if grid.data.len() != expected_len {
        return Err(format!(
            "OccupancyGrid data length mismatch: expected {}, got {}",
            expected_len,
            grid.data.len()
        ));
    }

    Ok(CostMap {
        width,
        height,
        resolution: resolution.into(),
        origin_x: grid.info.origin.position.x,
        origin_y: grid.info.origin.position.y,
        costs: CostMap::convert_ros_data(grid.data.iter().copied()),
        last_update: ros_time_to_core(grid.header.stamp),
    })
}

/// `common::CostMap` -> ROS 1 `nav_msgs/OccupancyGrid`（支持自定义代价映射函数）
pub fn build_occupancy_grid_with_mapper(
    costmap: &CostMap,
    frame_id: &str,
    ts: Timestamp,
    mapper: impl Fn(f32) -> i8,
) -> OccupancyGrid {
    let stamp = core_to_ros_time(ts);
    let data: Vec<i8> = costmap.costs.iter().copied().map(mapper).collect();

    OccupancyGrid {
        header: Header {
            seq: 0,
            stamp,
            frame_id: frame_id.to_string(),
        },
        info: MapMetaData {
            map_load_time: stamp,
            resolution: costmap.resolution as f32,
            width: costmap.width as u32,
            height: costmap.height as u32,
            origin: Pose {
                position: Point {
                    x: costmap.origin_x,
                    y: costmap.origin_y,
                    z: 0.0,
                },
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
        },
        data,
    }
}

/// `common::CostMap` -> ROS 1 `nav_msgs/OccupancyGrid`
///
/// 默认代价映射规则：`NaN -> -1`（未知），其余 `clamp(0.0, 1.0) * 100.0` 四舍五入为 `0..=100`
pub fn build_occupancy_grid(costmap: &CostMap, frame_id: &str, ts: Timestamp) -> OccupancyGrid {
    build_occupancy_grid_with_mapper(costmap, frame_id, ts, |c| {
        if c.is_nan() {
            -1
        } else {
            (c.clamp(0.0, 1.0) * 100.0).round() as i8
        }
    })
}
