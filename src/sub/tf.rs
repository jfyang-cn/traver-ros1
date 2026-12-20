use std::sync::{Arc, RwLock};
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use rosrust::{error::Error, Subscriber};
use rosrust_msg::tf2_msgs::TFMessage;
use common::{TfBuffer, Timestamp};

pub struct TfSubscriber {
    _tf_sub: Subscriber,
    _tf_static_sub: Subscriber,
    tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>>,
}

fn handle_tf_message(
    msg: &TFMessage,
    buffers: &Arc<RwLock<Vec<Arc<TfBuffer>>>>,
) {
    let guard = match buffers.read() {
        Ok(g) => g,
        Err(poisoned) => {
            rosrust::ros_warn!("tf_buffers read lock poisoned, recovering");
            poisoned.into_inner()
        }
    };

    if guard.is_empty() {
        return;
    }

    for tf in &msg.transforms {
        let timestamp = Timestamp {
            sec: tf.header.stamp.sec as i64,
            nanosec: tf.header.stamp.nsec,
        };
        let t = &tf.transform.translation;
        let q = &tf.transform.rotation;

        let pose = Isometry3::from_parts(
            Translation3::new(t.x, t.y, t.z),
            UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
        );

        for buf in guard.iter() {
            buf.push_transform(
                &tf.header.frame_id,
                &tf.child_frame_id,
                timestamp,
                &pose,
            );
        }
    }
}

impl TfSubscriber {
    pub fn new() -> Result<Arc<Self>, Error> {
        let tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>> = Arc::new(RwLock::new(Vec::new()));

        let buffers_for_tf = Arc::clone(&tf_buffers);
        let tf_sub = rosrust::subscribe::<TFMessage, _>("/tf", 100, move |msg| {
            handle_tf_message(&msg, &buffers_for_tf);
        })?;

        let buffers_for_tf_static = Arc::clone(&tf_buffers);
        let tf_static_sub = rosrust::subscribe::<TFMessage, _>("/tf_static", 100, move |msg| {
            handle_tf_message(&msg, &buffers_for_tf_static);
        })?;

        Ok(Arc::new(Self {
            _tf_sub: tf_sub,
            _tf_static_sub: tf_static_sub,
            tf_buffers,
        }))
    }

    /// 注册一个新的 TfBuffer，供订阅回调写入数据
    pub fn register_buffer(&self, buffer: Arc<TfBuffer>) {
        let mut guard = match self.tf_buffers.write() {
            Ok(g) => g,
            Err(poisoned) => {
                rosrust::ros_warn!("tf_buffers write lock poisoned, recovering");
                poisoned.into_inner()
            }
        };

        // 避免重复注册同一个 Arc 实例
        if !guard.iter().any(|existing| Arc::ptr_eq(existing, &buffer)) {
            guard.push(buffer);
        }
    }

    /// 可选：模块卸载或不再需要时移除对应的 TfBuffer
    pub fn unregister_buffer(&self, buffer: &Arc<TfBuffer>) {
        let mut guard = match self.tf_buffers.write() {
            Ok(g) => g,
            Err(poisoned) => {
                rosrust::ros_warn!("tf_buffers write lock poisoned, recovering");
                poisoned.into_inner()
            }
        };

        guard.retain(|existing| !Arc::ptr_eq(existing, buffer));
    }
}
