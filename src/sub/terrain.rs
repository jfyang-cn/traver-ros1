use std::sync::{Arc, OnceLock};

use patrol_proto::terrain::TerrainHandler;
use rosrust::Service;
use rosrust_msg::std_srvs::{Empty, EmptyRes};

pub struct TerrainSubscriber {
    _clear_map_srv: Service,
    handler: Arc<OnceLock<Arc<dyn TerrainHandler>>>,
}

impl TerrainSubscriber {
    pub fn new() -> Result<Self, Box<dyn std::error::Error>> {
        let handler: Arc<OnceLock<Arc<dyn TerrainHandler>>> = Arc::new(OnceLock::new());
        let handler_cb = Arc::clone(&handler);

        let clear_map_srv =
            rosrust::service::<Empty, _>("/elevation_mapping/clear_map", move |_req| {
                if let Some(h) = handler_cb.get() {
                    h.clear_map();
                } else {
                    log::warn!("clear_map called before TerrainHandler was set");
                }
                Ok(EmptyRes {})
            })?;

        Ok(Self {
            _clear_map_srv: clear_map_srv,
            handler,
        })
    }

    pub fn set_handler(&self, handler: Arc<dyn TerrainHandler>) {
        if self.handler.set(handler).is_err() {
            log::warn!("TerrainHandler already set, ignoring duplicate set_handler call");
        }
    }
}
