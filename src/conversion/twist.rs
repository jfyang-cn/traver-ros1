use common::Twist as CoreTwist;
use nalgebra::Vector3;
use rosrust_msg::geometry_msgs::{Twist as RosTwist, Vector3 as RosVector3};

/// common::Twist -> geometry_msgs/Twist
pub fn core_twist_to_ros1(cmd: &CoreTwist) -> RosTwist {
    RosTwist {
        linear: RosVector3 {
            x: cmd.linear.x,
            y: cmd.linear.y,
            z: cmd.linear.z,
        },
        angular: RosVector3 {
            x: cmd.angular.x,
            y: cmd.angular.y,
            z: cmd.angular.z,
        },
    }
}

/// geometry_msgs/Twist -> common::Twist
pub fn ros1_twist_to_core(msg: &RosTwist) -> CoreTwist {
    CoreTwist {
        linear: Vector3::new(msg.linear.x, msg.linear.y, msg.linear.z),
        angular: Vector3::new(msg.angular.x, msg.angular.y, msg.angular.z),
    }
}
