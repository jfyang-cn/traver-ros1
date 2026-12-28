use async_trait::async_trait;
use common::Timestamp;
use rosrust::Publisher;
use rosrust_msg::geometry_msgs::{Point, Pose, Quaternion};
use rosrust_msg::nav_msgs::{MapMetaData, OccupancyGrid};
use rosrust_msg::sensor_msgs::PointCloud2;
use rosrust_msg::std_msgs::Header;
use terrain::analysis::TerrainFeatureMap;
use terrain::traversability::TraversabilityMap;
use terrain::{PublishError, TerrainPublisher};

use crate::conversion::{build_pointcloud2, build_terrain_features_cloud, core_to_ros_time};

pub struct RosTerrainPublisher {
    elevation_pub: Publisher<PointCloud2>,
    features_pub: Publisher<PointCloud2>,
    costmap_pub: Publisher<OccupancyGrid>,
}

impl RosTerrainPublisher {
    pub fn new(
        elevation_topic: &str,
        features_topic: &str,
        costmap_topic: &str,
        queue_size: usize,
    ) -> Result<Self, PublishError> {
        let elevation_pub = rosrust::publish::<PointCloud2>(elevation_topic.trim(), queue_size)
            .map_err(|e| PublishError(e.to_string()))?;
        let features_pub = rosrust::publish::<PointCloud2>(features_topic.trim(), queue_size)
            .map_err(|e| PublishError(e.to_string()))?;
        let costmap_pub = rosrust::publish::<OccupancyGrid>(costmap_topic.trim(), queue_size)
            .map_err(|e| PublishError(e.to_string()))?;

        Ok(Self {
            elevation_pub,
            features_pub,
            costmap_pub,
        })
    }
}

#[async_trait]
impl TerrainPublisher for RosTerrainPublisher {
    async fn pub_elevation_cloud(
        &self,
        points: &[[f32; 3]],
        frame_id: &str,
        seq: u32,
        ts: Timestamp,
    ) -> Result<(), PublishError> {
        let msg = build_pointcloud2(points, frame_id, seq, ts);
        self.elevation_pub
            .send(msg)
            .map_err(|e| PublishError(e.to_string()))
    }

    async fn pub_traversability_features(
        &self,
        features: &TerrainFeatureMap,
        frame_id: &str,
    ) -> Result<(), PublishError> {
        let msg = build_terrain_features_cloud(features, frame_id);
        self.features_pub
            .send(msg)
            .map_err(|e| PublishError(e.to_string()))
    }

    async fn pub_traversability_costmap(
        &self,
        traversability: &TraversabilityMap,
        frame_id: &str,
    ) -> Result<(), PublishError> {
        let stamp = core_to_ros_time(traversability.timestamp);
        let mut data = Vec::new();
        traversability.to_occupancy_data(&mut data);

        let res = traversability.resolution;
        let msg = OccupancyGrid {
            header: Header {
                seq: 0,
                stamp,
                frame_id: frame_id.to_string(),
            },
            info: MapMetaData {
                map_load_time: stamp,
                resolution: res,
                width: traversability.size_x as u32,
                height: traversability.size_y as u32,
                origin: Pose {
                    position: Point {
                        x: traversability.origin_cell_x as f64 * res as f64,
                        y: traversability.origin_cell_y as f64 * res as f64,
                        z: 0.0,
                    },
                    orientation: Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
            },
            data,
        };

        self.costmap_pub
            .send(msg)
            .map_err(|e| PublishError(e.to_string()))
    }
}
