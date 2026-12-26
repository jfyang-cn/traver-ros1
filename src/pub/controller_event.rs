use async_trait::async_trait;
use patrol_proto::messages::{GoalFeedback, GoalResult, PublishError};
use patrol_proto::ports::ControllerEventPublisher;
use rosrust::{Message, Publisher};
use rosrust_msg::std_msgs::String as RosString;

use crate::conversion::{encode_goal_feedback_json, encode_goal_result_json};

#[derive(Debug, Clone)]
pub struct ControllerEventPubTopics {
    pub feedback: String,
    pub result: String,
}

impl ControllerEventPubTopics {
    fn normalize(topic: &str) -> String {
        topic.trim().to_string()
    }
}

pub struct Ros1ControllerEventPublisher {
    feedback_pub: Publisher<RosString>,
    result_pub: Publisher<RosString>,
}

impl Ros1ControllerEventPublisher {
    pub fn new(topics: ControllerEventPubTopics, queue_size: usize) -> Result<Self, PublishError> {
        let feedback_pub = rosrust::publish::<RosString>(
            &ControllerEventPubTopics::normalize(&topics.feedback),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let result_pub = rosrust::publish::<RosString>(
            &ControllerEventPubTopics::normalize(&topics.result),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            feedback_pub,
            result_pub,
        })
    }

    fn publish_msg<T: Message>(publisher: &Publisher<T>, msg: T) -> Result<(), PublishError> {
        publisher
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }
}

#[async_trait]
impl ControllerEventPublisher for Ros1ControllerEventPublisher {
    async fn pub_feedback(&self, feedback: &GoalFeedback) -> Result<(), PublishError> {
        let payload = encode_goal_feedback_json(feedback)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        Self::publish_msg(&self.feedback_pub, RosString { data: payload })
    }

    async fn pub_result(&self, result: &GoalResult) -> Result<(), PublishError> {
        let payload = encode_goal_result_json(result)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        Self::publish_msg(&self.result_pub, RosString { data: payload })
    }
}
