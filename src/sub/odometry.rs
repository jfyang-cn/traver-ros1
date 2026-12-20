use std::sync::Arc;

use common::TfBuffer;
use rosrust_msg::nav_msgs::Odometry;

use crate::conversion::{odometry_to_isometry3, ros_time_to_core};

pub struct OdometrySubscriber {
    _odom_sub: rosrust::Subscriber,
}

impl OdometrySubscriber {
    pub fn new(
        topic: &str,
        queue_size: u32,
        odom_buf: Arc<TfBuffer>,
    ) -> Result<Self, rosrust::error::Error> {
        let odom_sub = rosrust::subscribe::<Odometry, _>(topic, queue_size as usize, move |msg| {
            let tf = odometry_to_isometry3(&msg);
            let ts = ros_time_to_core(msg.header.stamp);
            odom_buf.push(ts, tf);
        })?;

        Ok(Self {
            _odom_sub: odom_sub,
        })
    }
}
