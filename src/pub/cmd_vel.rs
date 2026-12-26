use common::Twist;
use patrol_proto::messages::PublishError;
use patrol_proto::ports::CmdVelPublisher;
use rosrust::Publisher;
use rosrust_msg::geometry_msgs::Twist as RosTwist;

use crate::conversion::core_twist_to_ros1;

pub struct Ros1CmdVelPublisher {
    cmd_vel_pub: Publisher<RosTwist>,
}

impl Ros1CmdVelPublisher {
    pub fn new(topic: &str, queue_size: usize) -> Result<Self, PublishError> {
        let key = topic.trim();
        let cmd_vel_pub = rosrust::publish::<RosTwist>(key, queue_size)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self { cmd_vel_pub })
    }
}

impl CmdVelPublisher for Ros1CmdVelPublisher {
    fn pub_cmd_vel(&self, cmd: &Twist) -> Result<(), PublishError> {
        if !cmd.is_finite() {
            return Err(PublishError::Serialization(format!(
                "non-finite cmd_vel rejected: {cmd:?}"
            )));
        }

        let msg = core_twist_to_ros1(cmd);
        self.cmd_vel_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }
}
