# One connected covered-traversable region in the current rolling raster.
# centroid is in TerrainFeatures.header.frame_id (odom for the local mapper;
# a later global rasterizer may republish this in map).
uint32 id
geometry_msgs/Point centroid
float32 area
uint32[] portal_ids
# Minimum clearance inside the region (ground to the lowest top-layer
# boundary, meters). Consumers compare against robot form heights h1/h2 to
# decide whether a form switch is required. This is a measurement; the
# form decision stays on the mission side.
float32 min_clearance
# Whether the robot cell belonged to this region at extraction time.
bool robot_inside
