use std::sync::Arc;

use rosrust::Service;
use rosrust_msg::std_srvs::{Empty, EmptyRes};
use terrain::TerrainHandler;

pub struct TerrainSubscriber {
    _clear_map_srv: Service,
}

impl TerrainSubscriber {
    pub fn new(
        clear_map_service: &str,
        handler: Arc<dyn TerrainHandler>,
    ) -> Result<Self, rosrust::error::Error> {
        let clear_map_srv = rosrust::service::<Empty, _>(clear_map_service, move |_req| {
            handler.clear_map();
            Ok(EmptyRes {})
        })?;

        Ok(Self {
            _clear_map_srv: clear_map_srv,
        })
    }
}
