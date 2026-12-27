use std::sync::{Arc, Mutex};

use common::ImuBuffer;
use rosrust::Subscriber;
use rosrust_msg::sensor_msgs::Imu as RosImu;

use crate::conversion::ros1_imu_to_core;

pub struct ImuSubscriber {
    _imu_sub: Subscriber,
    imu_buf: Arc<Mutex<ImuBuffer>>,
}

impl ImuSubscriber {
    pub fn new(
        topic: &str,
        queue_size: usize,
        imu_buf: Arc<Mutex<ImuBuffer>>,
    ) -> Result<Self, rosrust::error::Error> {
        let topic_log = topic.to_string();
        let buf = Arc::clone(&imu_buf);
        let imu_sub = rosrust::subscribe::<RosImu, _>(topic, queue_size, move |msg| {
            let imu = ros1_imu_to_core(&msg);
            if !imu.is_finite() {
                log::warn!("skipping non-finite IMU sample ({topic_log}): ts={}", imu.timestamp);
                return;
            }

            let mut guard = match buf.lock() {
                Ok(g) => g,
                Err(poisoned) => {
                    log::warn!("imu_buf mutex poisoned ({topic_log}), recovering");
                    poisoned.into_inner()
                }
            };
            guard.push(imu);
        })?;

        Ok(Self {
            _imu_sub: imu_sub,
            imu_buf,
        })
    }

    pub fn buffer(&self) -> Arc<Mutex<ImuBuffer>> {
        Arc::clone(&self.imu_buf)
    }
}
