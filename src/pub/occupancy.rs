use async_trait::async_trait;
use common::Timestamp;
use rosrust::Publisher;
use rosrust_msg::geometry_msgs::{Point, Pose, Quaternion};
use rosrust_msg::nav_msgs::{MapMetaData, OccupancyGrid};
use rosrust_msg::sensor_msgs::PointCloud2;
use rosrust_msg::std_msgs::Header;
use terrain::{COST_UNKNOWN, OccupancyPublisher, OccupancySnapshot, PublishError};

use crate::conversion::{build_pointcloud2, core_to_ros_time};

pub struct RosOccupancyPublisher {
    costmap_pub: Publisher<OccupancyGrid>,
    cloud_pub: Publisher<PointCloud2>,
}

impl RosOccupancyPublisher {
    pub fn new(
        costmap_topic: &str,
        cloud_topic: &str,
        queue_size: usize,
    ) -> Result<Self, PublishError> {
        let costmap_pub = rosrust::publish::<OccupancyGrid>(costmap_topic.trim(), queue_size)
            .map_err(|e| PublishError(e.to_string()))?;
        let cloud_pub = rosrust::publish::<PointCloud2>(cloud_topic.trim(), queue_size)
            .map_err(|e| PublishError(e.to_string()))?;

        Ok(Self {
            costmap_pub,
            cloud_pub,
        })
    }
}

#[async_trait]
impl OccupancyPublisher for RosOccupancyPublisher {
    async fn pub_occupancy_costmap(
        &self,
        snapshot: &OccupancySnapshot,
        frame_id: &str,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let stamp = core_to_ros_time(ts);
        let data: Vec<i8> = snapshot
            .data
            .iter()
            .map(|&v| {
                if v == COST_UNKNOWN {
                    -1
                } else {
                    ((v as f32 / 254.0) * 100.0).round() as i8
                }
            })
            .collect();

        let msg = OccupancyGrid {
            header: Header {
                seq: snapshot.seq as u32,
                stamp,
                frame_id: frame_id.to_string(),
            },
            info: MapMetaData {
                map_load_time: stamp,
                resolution: snapshot.resolution,
                width: snapshot.width as u32,
                height: snapshot.height as u32,
                origin: Pose {
                    position: Point {
                        x: snapshot.origin_x as f64,
                        y: snapshot.origin_y as f64,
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
        };

        self.costmap_pub
            .send(msg)
            .map_err(|e| PublishError(e.to_string()))
    }

    async fn pub_occupancy_cloud(
        &self,
        points: &[[f32; 3]],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let msg = build_pointcloud2(points, frame_id, seq, ts);
        self.cloud_pub
            .send(msg)
            .map_err(|e| PublishError(e.to_string()))
    }
}
