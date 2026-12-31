use async_trait::async_trait;
use common::{CostMap, Timestamp};
use patrol_proto::messages::PublishError;
use patrol_proto::terrain::CostMapPublisher;
use rosrust::Publisher;
use rosrust_msg::nav_msgs::OccupancyGrid;
use rosrust_msg::sensor_msgs::PointCloud2;

use crate::conversion::{build_occupancy_grid, build_pointcloud2, build_pointcloud2_fields};

pub struct RosTerrainPublisher {
    elevation_pub: Publisher<PointCloud2>,
    features_pub: Publisher<PointCloud2>,
    costmap_pub: Publisher<OccupancyGrid>,
}

impl RosTerrainPublisher {
    pub fn new(
        elevation_topic: &str,
        features_topic: &str,
        costmap_topic: &str,
        queue_size: usize,
    ) -> Result<Self, PublishError> {
        let elevation_pub = rosrust::publish::<PointCloud2>(elevation_topic.trim(), queue_size)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let features_pub = rosrust::publish::<PointCloud2>(features_topic.trim(), queue_size)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let costmap_pub = rosrust::publish::<OccupancyGrid>(costmap_topic.trim(), queue_size)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            elevation_pub,
            features_pub,
            costmap_pub,
        })
    }

    pub async fn pub_elevation_cloud(
        &self,
        points: &[[f32; 3]],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let msg = build_pointcloud2(points, frame_id, seq, ts);
        self.elevation_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }

    pub async fn pub_features_cloud(
        &self,
        fields: &[&str],
        data: &[f32],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        if fields.is_empty() {
            return Err(PublishError::Serialization(
                "point cloud fields cannot be empty".to_string(),
            ));
        }
        if !data.len().is_multiple_of(fields.len()) {
            return Err(PublishError::Serialization(format!(
                "point cloud data length {} is not divisible by field count {}",
                data.len(),
                fields.len()
            )));
        }

        let msg = build_pointcloud2_fields(fields, data, frame_id, seq, ts);
        self.features_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }

    pub async fn pub_traversability_costmap(
        &self,
        costmap: &CostMap,
        frame_id: &str,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let msg = build_occupancy_grid(costmap, frame_id, ts);
        self.costmap_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }
}

#[async_trait]
impl CostMapPublisher for RosTerrainPublisher {
    async fn pub_costmap(
        &self,
        costmap: &CostMap,
        frame_id: &str,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        self.pub_traversability_costmap(costmap, frame_id, ts).await
    }
}
