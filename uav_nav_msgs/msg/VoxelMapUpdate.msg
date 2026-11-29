# Changes of the occupancy map, for subscribers outside the navigation container (rosbag,
# remote tools, servers run as separate processes): far smaller than the whole map on every
# scan. uav_nav_core::VoxelMapAssembler rebuilds the map from them.
#
# Cells are Bonxai cell coordinates as in VoxelMap: x0, y0, z0, x1, y1, z1, ...
std_msgs/Header header
float64 resolution
# Increases by one with every update. A receiver that sees a gap has missed one and waits
# for the next keyframe.
uint64 sequence
# true: `added` is the whole map (and `removed` is empty); drop what you have. Sent
# periodically, and after the map was reset or loaded.
bool keyframe
int32[] added
int32[] removed
# Space the lidar has seen (free or occupied), as 8^3-voxel chunks: chunk key i (voxels
# 8 * seen_keys[3i..3i+2] ...) has seen_words[8i..8i+7], bit x + 8 y of word z set for each
# seen voxel. Only chunks that changed (all of them in a keyframe); all words 0 = forgotten.
int32[] seen_keys
uint64[] seen_words
