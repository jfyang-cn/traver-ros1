use common::Imu as CoreImu;
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use rosrust_msg::sensor_msgs::Imu as RosImu;

fn cov_to_matrix3(cov: &[f64; 9]) -> Option<Matrix3<f64>> {
    if cov[0] < 0.0 {
        None
    } else {
        Some(Matrix3::from_row_slice(cov))
    }
}

/// ROS 1 `sensor_msgs/Imu` -> `common::Imu`
pub fn ros1_imu_to_core(msg: &RosImu) -> CoreImu {
    let timestamp =
        msg.header.stamp.sec as i64 * 1_000_000_000 + msg.header.stamp.nsec as i64;

    let orientation = if msg.orientation_covariance[0] < 0.0 {
        None
    } else {
        let q = &msg.orientation;
        let norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if norm_sq.is_finite() && norm_sq >= 1e-12 {
            Some(UnitQuaternion::from_quaternion(Quaternion::new(
                q.w, q.x, q.y, q.z,
            )))
        } else {
            None
        }
    };

    let w = &msg.angular_velocity;
    let a = &msg.linear_acceleration;

    CoreImu {
        timestamp,
        orientation,
        angular_velocity: Vector3::new(w.x, w.y, w.z),
        linear_acceleration: Vector3::new(a.x, a.y, a.z),
        orientation_covariance: cov_to_matrix3(&msg.orientation_covariance),
        angular_velocity_covariance: cov_to_matrix3(&msg.angular_velocity_covariance),
        linear_acceleration_covariance: cov_to_matrix3(&msg.linear_acceleration_covariance),
    }
}
