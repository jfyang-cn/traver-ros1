use async_trait::async_trait;
use common::Timestamp;
use rosrust::Publisher;
use rosrust_msg::sensor_msgs::PointCloud2;
use terrain::{PointCloudPublisher, PublishError};

use crate::conversion::build_pointcloud2_xyzi;

pub struct RosPointCloudPublisher {
    cloud_pub: Publisher<PointCloud2>,
}

impl RosPointCloudPublisher {
    pub fn new(topic: &str, queue_size: usize) -> Result<Self, PublishError> {
        let cloud_pub = rosrust::publish::<PointCloud2>(topic.trim(), queue_size)
            .map_err(|e| PublishError(e.to_string()))?;

        Ok(Self { cloud_pub })
    }
}

#[async_trait]
impl PointCloudPublisher for RosPointCloudPublisher {
    async fn pub_point_cloud(
        &self,
        points: &[[f32; 4]],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        if points.is_empty() {
            return Err(PublishError("cannot publish empty point cloud".to_string()));
        }

        let msg = build_pointcloud2_xyzi(points, frame_id, seq, ts);
        self.cloud_pub
            .send(msg)
            .map_err(|e| PublishError(e.to_string()))
    }
}
