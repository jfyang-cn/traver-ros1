use std::sync::Arc;

use async_trait::async_trait;
use common::{CostMap, Timestamp};
use patrol_proto::messages::PublishError;
use patrol_proto::terrain::CostMapPublisher;
use rosrust::Publisher;
use rosrust_msg::nav_msgs::OccupancyGrid;

use crate::conversion::build_occupancy_grid_with_mapper;

pub type CostMapper = Arc<dyn Fn(f32) -> i8 + Send + Sync>;

pub struct RosCostMapPublisher {
    costmap_pub: Publisher<OccupancyGrid>,
    mapper: CostMapper,
}

impl RosCostMapPublisher {
    pub fn new(topic: &str, queue_size: usize) -> Result<Self, PublishError> {
        Self::with_mapper(topic, queue_size, |c: f32| {
            if c.is_nan() {
                -1
            } else {
                (c.clamp(0.0, 1.0) * 100.0).round() as i8
            }
        })
    }

    pub fn with_mapper<F>(topic: &str, queue_size: usize, mapper: F) -> Result<Self, PublishError>
    where
        F: Fn(f32) -> i8 + Send + Sync + 'static,
    {
        let costmap_pub = rosrust::publish::<OccupancyGrid>(topic.trim(), queue_size)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            costmap_pub,
            mapper: Arc::new(mapper),
        })
    }
}

#[async_trait]
impl CostMapPublisher for RosCostMapPublisher {
    async fn pub_costmap(
        &self,
        costmap: &CostMap,
        frame_id: &str,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let msg = build_occupancy_grid_with_mapper(costmap, frame_id, ts, |c| (self.mapper)(c));
        self.costmap_pub
            .send(msg)
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))
    }
}
