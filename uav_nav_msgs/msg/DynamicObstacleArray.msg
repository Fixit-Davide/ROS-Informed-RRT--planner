# Moving objects seen in the latest lidar scan (uav_perception). Published with every scan,
# also when it is empty: an empty array means nothing is moving any more.
std_msgs/Header header
DynamicObstacle[] obstacles
