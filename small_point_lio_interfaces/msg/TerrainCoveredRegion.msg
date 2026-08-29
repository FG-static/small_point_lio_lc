# One connected covered-traversable region in the current rolling raster.
# centroid is in TerrainFeatures.header.frame_id (odom for the local mapper;
# a later global rasterizer may republish this in map).
uint32 id
geometry_msgs/Point centroid
float32 area
uint32[] portal_ids
