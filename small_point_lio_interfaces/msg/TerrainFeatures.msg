# Semantic terrain features for decision making.
# Not a Nav2 cost field. Do not encode portals as OccupancyGrid values.
#
# header.frame_id is the current raster frame. The local rolling mapper uses
# odom. A later map-frame rasterizer should republish poses in map with
# stable ids instead of mosaicing these OccupancyGrids across PGO jumps.
std_msgs/Header header
TerrainCoveredRegion[] regions
TerrainPortal[] portals
