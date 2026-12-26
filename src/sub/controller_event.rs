use std::sync::Arc;

use anyhow::Result;
use patrol_proto::ports::ControllerEventHandler;
use rosrust::Subscriber;
use rosrust_msg::std_msgs::String as RosString;

use crate::conversion::{decode_goal_feedback_json, decode_goal_result_json};

#[derive(Debug, Clone)]
pub struct ControllerEventTopics {
    pub feedback: String,
    pub result: String,
}

impl ControllerEventTopics {
    fn normalize(topic: &str) -> String {
        topic.trim().to_string()
    }
}

pub struct ControllerEventSubscriber {
    _feedback_sub: Subscriber,
    _result_sub: Subscriber,
}

impl ControllerEventSubscriber {
    pub fn new(
        topics: ControllerEventTopics,
        queue_size: usize,
        handler: Arc<dyn ControllerEventHandler>,
    ) -> Result<Self> {
        let feedback_key = ControllerEventTopics::normalize(&topics.feedback);
        let h_feedback = Arc::clone(&handler);
        let feedback_key_log = feedback_key.clone();
        let feedback_sub =
            rosrust::subscribe::<RosString, _>(&feedback_key, queue_size, move |msg| {
                match decode_goal_feedback_json(&msg.data) {
                    Ok(feedback) => h_feedback.handle_feedback(feedback),
                    Err(e) => log::error!("解析 feedback ({feedback_key_log}) 失败: {e:#}"),
                }
            })
            .map_err(|e| anyhow::anyhow!("创建 feedback Subscriber ({feedback_key}) 失败: {e}"))?;

        let result_key = ControllerEventTopics::normalize(&topics.result);
        let h_result = handler;
        let result_key_log = result_key.clone();
        let result_sub =
            rosrust::subscribe::<RosString, _>(&result_key, queue_size, move |msg| {
                match decode_goal_result_json(&msg.data) {
                    Ok(result) => h_result.handle_result(result),
                    Err(e) => log::error!("解析 result ({result_key_log}) 失败: {e:#}"),
                }
            })
            .map_err(|e| anyhow::anyhow!("创建 result Subscriber ({result_key}) 失败: {e}"))?;

        Ok(Self {
            _feedback_sub: feedback_sub,
            _result_sub: result_sub,
        })
    }
}
