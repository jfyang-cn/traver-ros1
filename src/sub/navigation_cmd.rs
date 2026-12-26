use std::sync::Arc;

use anyhow::Result;
use patrol_proto::commands::ModeKind;
use patrol_proto::ports::NavigationHandler;
use rosrust::Subscriber;
use rosrust_msg::actionlib_msgs::GoalID;
use rosrust_msg::geometry_msgs::PoseStamped;
use rosrust_msg::nav_msgs::Path as Ros1Path;
use rosrust_msg::std_msgs::String as RosString;

use crate::conversion::{ros1_path_to_core, ros1_pose_stamped_to_core};

#[derive(Debug, Clone)]
pub struct NavigationCmdTopics {
    pub set_plan: String,
    pub set_goal: String,
    pub cancel: String,
    pub set_mode: String,
}

impl NavigationCmdTopics {
    fn normalize(topic: &str) -> String {
        topic.trim().to_string()
    }
}

pub struct NavigationCommandSubscriber {
    _set_plan_sub: Subscriber,
    _set_goal_sub: Subscriber,
    _cancel_sub: Subscriber,
    _set_mode_sub: Subscriber,
}

impl NavigationCommandSubscriber {
    pub fn new(
        topics: NavigationCmdTopics,
        queue_size: usize,
        handler: Arc<dyn NavigationHandler>,
    ) -> Result<Self> {
        // 1. set_plan (nav_msgs/Path)
        let set_plan_key = NavigationCmdTopics::normalize(&topics.set_plan);
        let h_plan = Arc::clone(&handler);
        let set_plan_sub = rosrust::subscribe::<Ros1Path, _>(&set_plan_key, queue_size, move |msg| {
            let core_path = ros1_path_to_core(&msg);
            h_plan.set_plan(core_path);
        })
        .map_err(|e| anyhow::anyhow!("创建 set_plan Subscriber ({set_plan_key}) 失败: {e}"))?;

        // 2. set_goal (geometry_msgs/PoseStamped -> common::Pose)
        let set_goal_key = NavigationCmdTopics::normalize(&topics.set_goal);
        let h_goal = Arc::clone(&handler);
        let set_goal_sub =
            rosrust::subscribe::<PoseStamped, _>(&set_goal_key, queue_size, move |msg| {
                let pose = ros1_pose_stamped_to_core(&msg, 0);
                h_goal.set_goal(pose);
            })
            .map_err(|e| anyhow::anyhow!("创建 set_goal Subscriber ({set_goal_key}) 失败: {e}"))?;

        // 3. cancel (actionlib_msgs/GoalID)
        let cancel_key = NavigationCmdTopics::normalize(&topics.cancel);
        let h_cancel = Arc::clone(&handler);
        let cancel_key_log = cancel_key.clone();
        let cancel_sub = rosrust::subscribe::<GoalID, _>(&cancel_key, queue_size, move |msg| {
            let id = msg.id.trim().to_string();
            if id.is_empty() {
                log::warn!("收到空 goal_id 的 cancel 消息 ({cancel_key_log})，触发 cancel");
            }
            h_cancel.cancel(id);
        })
        .map_err(|e| anyhow::anyhow!("创建 cancel Subscriber ({cancel_key}) 失败: {e}"))?;

        // 4. set_mode (std_msgs/String JSON {"goal_id": "...", "mode": ...})
        let set_mode_key = NavigationCmdTopics::normalize(&topics.set_mode);
        let h_mode = handler;
        let set_mode_key_log = set_mode_key.clone();
        let set_mode_sub =
            rosrust::subscribe::<RosString, _>(&set_mode_key, queue_size, move |msg| {
                #[derive(serde::Deserialize)]
                struct ModeCmd {
                    goal_id: String,
                    mode: ModeKind,
                }
                match serde_json::from_str::<ModeCmd>(&msg.data) {
                    Ok(cmd) => h_mode.set_mode(cmd.goal_id, cmd.mode),
                    Err(e) => log::error!("解析 set_mode ({set_mode_key_log}) 失败: {e:#}"),
                }
            })
            .map_err(|e| anyhow::anyhow!("创建 set_mode Subscriber ({set_mode_key}) 失败: {e}"))?;

        Ok(Self {
            _set_plan_sub: set_plan_sub,
            _set_goal_sub: set_goal_sub,
            _cancel_sub: cancel_sub,
            _set_mode_sub: set_mode_sub,
        })
    }
}
