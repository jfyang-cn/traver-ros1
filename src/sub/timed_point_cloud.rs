use std::sync::{Arc, Mutex};

use common::{PointCloudFilter, TimedPointCloudBuffer};
use rosrust::Subscriber;
use rosrust_msg::sensor_msgs::PointCloud2;

use crate::conversion::ros1_pointcloud2_to_timed_cloud;

pub struct TimedPointCloudSubscriber {
    _cloud_sub: Subscriber,
    cloud_buf: Arc<Mutex<TimedPointCloudBuffer>>,
}

impl TimedPointCloudSubscriber {
    pub fn new(
        topic: &str,
        queue_size: usize,
        cloud_buf: Arc<Mutex<TimedPointCloudBuffer>>,
        filter: Option<PointCloudFilter>,
    ) -> Result<Self, rosrust::error::Error> {
        let topic_log = topic.to_string();
        let buf = Arc::clone(&cloud_buf);
        let cloud_sub = rosrust::subscribe::<PointCloud2, _>(topic, queue_size, move |msg| {
            let cloud = match ros1_pointcloud2_to_timed_cloud(&msg, filter.as_ref()) {
                Ok(c) => c,
                Err(e) => {
                    log::warn!("skipping invalid PointCloud2 ({topic_log}): {e}");
                    return;
                }
            };

            let mut guard = match buf.lock() {
                Ok(g) => g,
                Err(poisoned) => {
                    log::warn!("cloud_buf mutex poisoned ({topic_log}), recovering");
                    poisoned.into_inner()
                }
            };
            guard.push(cloud);
        })?;

        Ok(Self {
            _cloud_sub: cloud_sub,
            cloud_buf,
        })
    }

    pub fn buffer(&self) -> Arc<Mutex<TimedPointCloudBuffer>> {
        Arc::clone(&self.cloud_buf)
    }
}
