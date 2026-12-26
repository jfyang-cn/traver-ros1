use async_trait::async_trait;
use common::{Path as CorePath, Pose as CorePose};
use patrol_proto::commands::ModeKind;
use patrol_proto::messages::{GoalFeedback, GoalResult, PublishError};
use patrol_proto::ports::{ControllerPublisher, GoalStatusReporter};
use rosrust::{Message, Publisher};
use rosrust_msg::actionlib_msgs::GoalID;
use rosrust_msg::geometry_msgs::PoseStamped as RosPoseStamped;
use rosrust_msg::nav_msgs::Path as RosPath;
use rosrust_msg::std_msgs::String as RosString;

use crate::conversion::{
    core_path_to_ros1, core_pose_to_stamped, encode_goal_feedback_json, encode_goal_result_json,
};

#[derive(Debug, Clone)]
pub struct NavigationPubTopics {
    /// 下游控制器路径 topic（用于 `ControllerPublisher::pub_path`）。
    pub path: String,
    /// 下游控制器单点目标 topic（用于 `ControllerPublisher::pub_goal`）。
    pub goal: String,
    /// 上游回显前瞻路径 topic（用于 `GoalStatusReporter::pub_follow_path`）。
    pub follow_path: String,
    pub mode: String,
    pub cancel: String,
    pub feedback: String,
    pub result: String,
    pub tick: String,
}

impl NavigationPubTopics {
    fn normalize(topic: &str) -> String {
        topic.trim().to_string()
    }
}

pub struct Ros1NavigationPublisher {
    path_pub: Publisher<RosPath>,
    goal_pub: Publisher<RosPoseStamped>,
    follow_path_pub: Publisher<RosPath>,
    mode_pub: Publisher<RosString>,
    cancel_pub: Publisher<GoalID>,
    feedback_pub: Publisher<RosString>,
    result_pub: Publisher<RosString>,
    tick_pub: Publisher<RosString>,
}

impl Ros1NavigationPublisher {
    pub fn new(topics: NavigationPubTopics, queue_size: usize) -> Result<Self, PublishError> {
        let path_pub = rosrust::publish::<RosPath>(
            &NavigationPubTopics::normalize(&topics.path),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let goal_pub = rosrust::publish::<RosPoseStamped>(
            &NavigationPubTopics::normalize(&topics.goal),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let follow_path_pub = rosrust::publish::<RosPath>(
            &NavigationPubTopics::normalize(&topics.follow_path),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let mode_pub = rosrust::publish::<RosString>(
            &NavigationPubTopics::normalize(&topics.mode),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let cancel_pub = rosrust::publish::<GoalID>(
            &NavigationPubTopics::normalize(&topics.cancel),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let feedback_pub = rosrust::publish::<RosString>(
            &NavigationPubTopics::normalize(&topics.feedback),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let result_pub = rosrust::publish::<RosString>(
            &NavigationPubTopics::normalize(&topics.result),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let tick_pub = rosrust::publish::<RosString>(
            &NavigationPubTopics::normalize(&topics.tick),
            queue_size,
        )
        .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            path_pub,
            goal_pub,
            follow_path_pub,
            mode_pub,
            cancel_pub,
            feedback_pub,
            result_pub,
            tick_pub,
        })
    }

    fn publish_msg<T: Message>(publisher: &Publisher<T>, msg: T) -> Result<(), PublishError> {
        publisher
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }

    fn publish_path(publisher: &Publisher<RosPath>, path: &CorePath) -> Result<(), PublishError> {
        let message =
            core_path_to_ros1(path).map_err(|e| PublishError::Serialization(e.to_string()))?;

        Self::publish_msg(publisher, message)
    }
}

#[async_trait]
impl ControllerPublisher for Ros1NavigationPublisher {
    async fn pub_path(&self, path: &CorePath) -> Result<(), PublishError> {
        Self::publish_path(&self.path_pub, path)
    }

    async fn pub_goal(&self, pose: &CorePose) -> Result<(), PublishError> {
        let message =
            core_pose_to_stamped(pose).map_err(|e| PublishError::Serialization(e.to_string()))?;

        Self::publish_msg(&self.goal_pub, message)
    }

    async fn pub_mode(
        &self,
        goal: &str,
        mode: ModeKind,
        timestamp: &str,
    ) -> Result<(), PublishError> {
        let _ = (goal, timestamp);
        let msg = RosString {
            data: mode.as_str().to_string(),
        };

        Self::publish_msg(&self.mode_pub, msg)
    }

    async fn pub_tick(&self) -> Result<(), PublishError> {
        let msg = RosString {
            data: String::new(),
        };

        Self::publish_msg(&self.tick_pub, msg)
    }

    async fn pub_cancel(&self, goal: &str, timestamp: &str) -> Result<(), PublishError> {
        let _ = timestamp;
        let msg = GoalID {
            stamp: Default::default(),
            id: goal.to_string(),
        };

        Self::publish_msg(&self.cancel_pub, msg)
    }
}

#[async_trait]
impl GoalStatusReporter for Ros1NavigationPublisher {
    async fn pub_follow_path(&self, path: &CorePath) -> Result<(), PublishError> {
        Self::publish_path(&self.follow_path_pub, path)
    }

    async fn pub_goal_feedback(&self, feedback: &GoalFeedback) -> Result<(), PublishError> {
        let payload = encode_goal_feedback_json(feedback)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        let msg = RosString { data: payload };

        Self::publish_msg(&self.feedback_pub, msg)
    }

    async fn pub_goal_result(&self, result: &GoalResult) -> Result<(), PublishError> {
        let payload = encode_goal_result_json(result)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        let msg = RosString { data: payload };

        Self::publish_msg(&self.result_pub, msg)
    }
}
