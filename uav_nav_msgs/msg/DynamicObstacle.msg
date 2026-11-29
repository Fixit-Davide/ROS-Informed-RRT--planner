# A moving object tracked by the perception node (uav_perception), in the header frame of the
# DynamicObstacleArray it comes in. Boxes are axis-aligned.
uint32 id                        # stays the same while the object is tracked
geometry_msgs/Point position     # centre of its box [m]
geometry_msgs/Vector3 velocity   # [m/s], estimated over the last scans
geometry_msgs/Vector3 size       # box edges [m]
# Box covering where it was over the last trail_time seconds (perception parameter): the map
# server clears this space from the static map, so the object leaves no trail of voxels.
geometry_msgs/Point trail_min
geometry_msgs/Point trail_max
