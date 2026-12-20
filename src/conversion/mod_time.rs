use common::Timestamp;
use rosrust_msg::std_msgs::Time;

/// ROS Time -> Timestamp
pub fn ros_time_to_core(t: Time) -> Timestamp {
    Timestamp::new(t.sec as i64, t.nsec)
}
