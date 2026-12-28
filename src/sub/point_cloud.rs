use std::sync::Arc;

use common::{FrameId, Point3D, PointCloud, PointCloudBuffer, Timestamp};
use rosrust::Subscriber;
use rosrust_msg::sensor_msgs::PointCloud2;

use crate::conversion::{parse_xyz, ros_time_to_core};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BufferId {
    Lidar,
    Base,
    Camera,
    Local,
}

impl From<BufferId> for FrameId {
    fn from(id: BufferId) -> Self {
        match id {
            BufferId::Lidar => FrameId::Lidar,
            BufferId::Base => FrameId::Base,
            BufferId::Camera => FrameId::Camera,
            BufferId::Local => FrameId::Local,
        }
    }
}

pub struct PointCloudSubscriber {
    _sub: Subscriber,
}

impl PointCloudSubscriber {
    pub fn new(
        topic: &str,
        queue_size: usize,
        frame_id: FrameId,
        buffer: Arc<PointCloudBuffer>,
    ) -> Result<Self, rosrust::error::Error> {
        let sub = rosrust::subscribe::<PointCloud2, _>(topic, queue_size, move |msg| {
            let points: Vec<Point3D> = parse_xyz(&msg);
            let timestamp: Timestamp = ros_time_to_core(msg.header.stamp);
            buffer.push(PointCloud {
                points,
                frame_id,
                timestamp,
            });
        })?;

        Ok(Self { _sub: sub })
    }
}
