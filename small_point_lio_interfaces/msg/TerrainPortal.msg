# Candidate entrance from open ground into a covered region.
# pose.header.frame_id is the raster frame (odom now; reserved for map).
# pose +x points from the open side into the covered interior.
# This is a semantic object for behavior trees, not a Nav2 occupancy value.
uint32 id
geometry_msgs/PoseStamped pose
float32 width
uint32 region_id
float32 confidence
