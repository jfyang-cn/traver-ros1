use std::sync::Arc;

use common::CostMapStore;
use rosrust::Subscriber;
use rosrust_msg::nav_msgs::OccupancyGrid;

use crate::conversion::occupancy_grid_to_core;

pub struct CostmapSubscriber {
    _costmap_sub: Subscriber,
}

impl CostmapSubscriber {
    pub fn new(
        topic: &str,
        queue_size: usize,
        store: Arc<CostMapStore>,
    ) -> Result<Self, rosrust::error::Error> {
        let topic_log = topic.to_string();
        let costmap_sub =
            rosrust::subscribe::<OccupancyGrid, _>(topic, queue_size, move |msg| {
                match occupancy_grid_to_core(&msg) {
                    Ok(map) => {
                        store.update(Arc::new(map));
                    }
                    Err(e) => {
                        log::error!("Failed to build costmap ({topic_log}): {e}");
                    }
                }
            })?;

        Ok(Self {
            _costmap_sub: costmap_sub,
        })
    }
}
