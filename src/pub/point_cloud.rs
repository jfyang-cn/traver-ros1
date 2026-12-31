use async_trait::async_trait;
use common::Timestamp;
use patrol_proto::messages::PublishError;
use patrol_proto::terrain::CloudPublisher;
use rosrust::Publisher;
use rosrust_msg::sensor_msgs::PointCloud2;

use crate::conversion::{build_pointcloud2, build_pointcloud2_fields, build_pointcloud2_xyzi};

pub struct RosPointCloudPublisher {
    cloud_pub: Publisher<PointCloud2>,
}

impl RosPointCloudPublisher {
    pub fn new(topic: &str, queue_size: usize) -> Result<Self, PublishError> {
        let cloud_pub = rosrust::publish::<PointCloud2>(topic.trim(), queue_size)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self { cloud_pub })
    }
}

#[async_trait]
impl CloudPublisher for RosPointCloudPublisher {
    async fn pub_cloud(
        &self,
        points: &[[f32; 3]],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let msg = build_pointcloud2(points, frame_id, seq, ts);
        self.cloud_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }

    async fn pub_cloud_xyzi(
        &self,
        points: &[[f32; 4]],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        if points.is_empty() {
            return Err(PublishError::Serialization(
                "cannot publish empty point cloud".to_string(),
            ));
        }

        let msg = build_pointcloud2_xyzi(points, frame_id, seq, ts);
        self.cloud_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }

    async fn pub_cloud_fields(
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
        self.cloud_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }
}
