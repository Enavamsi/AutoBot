# 1. Purge isolating environment variables
unset AMENT_PREFIX_PATH
unset COLCON_PREFIX_PATH

# 2. Source the base system installation (For ROS 2 Jazzy)
source /opt/ros/jazzy/setup.bash

# 3. Source your current workspace setup file
source install/setup.bash


pkill -f gz
