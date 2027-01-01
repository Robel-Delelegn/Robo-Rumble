# ROS 2 settings for matches. ./play loads this by itself; for your own tests: source engine/ros2/env.sh
# It starts from clean values, so what your terminal has set up for other robots does not matter.
_here="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
if [ -f /opt/ros/jazzy/setup.sh ] && [ -f "$_here/install/unitree_go/share/unitree_go/package.sh" ]; then
  . /opt/ros/jazzy/setup.sh
  COLCON_CURRENT_PREFIX="$_here/install" . "$_here/install/local_setup.sh"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export CYCLONEDDS_URI="file://$_here/cyclonedds.xml"
unset _here
