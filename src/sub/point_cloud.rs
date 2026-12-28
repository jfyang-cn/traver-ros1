use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock};

use common::{FrameId, Point3D, PointCloud, PointCloudBuffer, Timestamp};
use rosrust::Subscriber;
use rosrust_msg::sensor_msgs::PointCloud2;

use crate::conversion::{parse_xyz, ros_time_to_core};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BufferId(pub u64);

pub struct PointCloudSubscriber {
    _sub: Subscriber,
    buffers: Arc<RwLock<HashMap<BufferId, Arc<PointCloudBuffer>>>>,
    next_id: AtomicU64,
}

impl PointCloudSubscriber {
    pub fn new(topic: &str, frame_id: FrameId) -> Result<Self, Box<dyn std::error::Error>> {
        let buffers: Arc<RwLock<HashMap<BufferId, Arc<PointCloudBuffer>>>> =
            Arc::new(RwLock::new(HashMap::new()));
        let buffers_cb = Arc::clone(&buffers);
        let topic_log = topic.to_string();

        let sub = rosrust::subscribe::<PointCloud2, _>(topic, 10, move |msg| {
            let guard = match buffers_cb.read() {
                Ok(g) => g,
                Err(poisoned) => {
                    log::warn!("PointCloudSubscriber ({topic_log}) read lock poisoned, recovering");
                    poisoned.into_inner()
                }
            };

            if guard.is_empty() {
                return;
            }

            let points: Vec<Point3D> = parse_xyz(&msg);
            let timestamp: Timestamp = ros_time_to_core(msg.header.stamp);
            let cloud = PointCloud {
                points,
                frame_id,
                timestamp,
            };

            for buf in guard.values() {
                buf.push(cloud.clone());
            }
        })?;

        Ok(Self {
            _sub: sub,
            buffers,
            next_id: AtomicU64::new(1),
        })
    }

    pub fn register(&self, buffer: Arc<PointCloudBuffer>) -> BufferId {
        let id = BufferId(self.next_id.fetch_add(1, Ordering::Relaxed));
        let mut guard = match self.buffers.write() {
            Ok(g) => g,
            Err(poisoned) => {
                log::warn!("PointCloudSubscriber write lock poisoned, recovering");
                poisoned.into_inner()
            }
        };
        guard.insert(id, buffer);
        id
    }

    pub fn unregister(&self, id: BufferId) -> Option<Arc<PointCloudBuffer>> {
        let mut guard = match self.buffers.write() {
            Ok(g) => g,
            Err(poisoned) => {
                log::warn!("PointCloudSubscriber write lock poisoned, recovering");
                poisoned.into_inner()
            }
        };
        guard.remove(&id)
    }

    pub fn subscriber_count(&self) -> usize {
        let guard = match self.buffers.read() {
            Ok(g) => g,
            Err(poisoned) => {
                log::warn!("PointCloudSubscriber read lock poisoned, recovering");
                poisoned.into_inner()
            }
        };
        guard.len()
    }
}
