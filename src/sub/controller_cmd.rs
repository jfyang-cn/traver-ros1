use std::sync::Arc;

use anyhow::Result;
use patrol_proto::commands::ModeKind;
use patrol_proto::ports::ControllerCommandHandler;
use rosrust::Subscriber;
use rosrust_msg::actionlib_msgs::GoalID;
use rosrust_msg::geometry_msgs::PoseStamped;
use rosrust_msg::nav_msgs::Path as Ros1Path;
use rosrust_msg::std_msgs::String as RosString;

use crate::conversion::{ros1_path_to_core, ros1_pose_stamped_to_core};

#[derive(Debug, Clone)]
pub struct ControllerCommandTopics {
    pub path: String,
    pub goal: String,
    pub mode: String,
    pub tick: String,
    pub cancel: String,
}

impl ControllerCommandTopics {
    fn normalize(topic: &str) -> String {
        topic.trim().to_string()
    }
}

pub struct ControllerCommandSubscriber {
    _path_sub: Subscriber,
    _goal_sub: Subscriber,
    _mode_sub: Subscriber,
    _tick_sub: Subscriber,
    _cancel_sub: Subscriber,
}

impl ControllerCommandSubscriber {
    pub fn new(
        topics: ControllerCommandTopics,
        queue_size: usize,
        handler: Arc<dyn ControllerCommandHandler>,
    ) -> Result<Self> {
        // 1. path (nav_msgs/Path)
        let path_key = ControllerCommandTopics::normalize(&topics.path);
        let h_path = Arc::clone(&handler);
        let path_sub = rosrust::subscribe::<Ros1Path, _>(&path_key, queue_size, move |msg| {
            let core_path = ros1_path_to_core(&msg);
            h_path.on_path(core_path);
        })
        .map_err(|e| anyhow::anyhow!("创建 path Subscriber ({path_key}) 失败: {e}"))?;

        // 2. goal (geometry_msgs/PoseStamped -> common::Pose)
        let goal_key = ControllerCommandTopics::normalize(&topics.goal);
        let h_goal = Arc::clone(&handler);
        let goal_sub =
            rosrust::subscribe::<PoseStamped, _>(&goal_key, queue_size, move |msg| {
                let pose = ros1_pose_stamped_to_core(&msg, 0);
                h_goal.on_goal(pose);
            })
            .map_err(|e| anyhow::anyhow!("创建 goal Subscriber ({goal_key}) 失败: {e}"))?;

        // 3. mode (std_msgs/String: JSON {"goal_id": "...", "mode": ...} 或纯 ModeKind 字符串)
        let mode_key = ControllerCommandTopics::normalize(&topics.mode);
        let h_mode = Arc::clone(&handler);
        let mode_key_log = mode_key.clone();
        let mode_sub = rosrust::subscribe::<RosString, _>(&mode_key, queue_size, move |msg| {
            #[derive(serde::Deserialize)]
            struct ModeCmd {
                goal_id: String,
                mode: ModeKind,
            }

            if let Ok(cmd) = serde_json::from_str::<ModeCmd>(&msg.data) {
                h_mode.on_mode(cmd.goal_id, cmd.mode);
                return;
            }

            match msg.data.trim().parse::<ModeKind>() {
                Ok(mode) => h_mode.on_mode(String::new(), mode),
                Err(e) => log::error!("解析 mode ({mode_key_log}) 失败: {e}"),
            }
        })
        .map_err(|e| anyhow::anyhow!("创建 mode Subscriber ({mode_key}) 失败: {e}"))?;

        // 4. tick (std_msgs/String: 空心跳消息)
        let tick_key = ControllerCommandTopics::normalize(&topics.tick);
        let h_tick = Arc::clone(&handler);
        let tick_sub = rosrust::subscribe::<RosString, _>(&tick_key, queue_size, move |_msg| {
            h_tick.on_tick();
        })
        .map_err(|e| anyhow::anyhow!("创建 tick Subscriber ({tick_key}) 失败: {e}"))?;

        // 5. cancel (actionlib_msgs/GoalID)
        let cancel_key = ControllerCommandTopics::normalize(&topics.cancel);
        let h_cancel = handler;
        let cancel_key_log = cancel_key.clone();
        let cancel_sub = rosrust::subscribe::<GoalID, _>(&cancel_key, queue_size, move |msg| {
            let id = msg.id.trim().to_string();
            if id.is_empty() {
                log::warn!("收到空 goal_id 的 cancel 消息 ({cancel_key_log})，触发 cancel");
            }
            h_cancel.on_cancel(id);
        })
        .map_err(|e| anyhow::anyhow!("创建 cancel Subscriber ({cancel_key}) 失败: {e}"))?;

        Ok(Self {
            _path_sub: path_sub,
            _goal_sub: goal_sub,
            _mode_sub: mode_sub,
            _tick_sub: tick_sub,
            _cancel_sub: cancel_sub,
        })
    }
}
