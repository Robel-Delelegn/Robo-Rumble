#!/usr/bin/env bash
# Prepares this folder: a private Python environment and Unitree's ROS 2 messages.
# Changes nothing outside this folder. Run it again at any time.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
missing=()
[ -f /opt/ros/jazzy/setup.sh ] || missing+=(ros-jazzy-ros-base)
[ -f /opt/ros/jazzy/lib/librmw_cyclonedds_cpp.so ] || missing+=(ros-jazzy-rmw-cyclonedds-cpp)
command -v colcon >/dev/null || missing+=(python3-colcon-common-extensions)
command -v g++ >/dev/null || missing+=(build-essential)
/usr/bin/python3 -c "import venv, ensurepip" 2>/dev/null || missing+=(python3-venv)
if [ ${#missing[@]} -gt 0 ]; then
  echo "Missing system packages. Install them, then run ./setup.sh again:"
  echo "  sudo apt install ${missing[*]}"
  [ -d /opt/ros/jazzy ] || echo "ROS 2 Jazzy needs its package source first, see https://docs.ros.org/en/jazzy/Installation.html"
  exit 1
fi
[ -x .venv/bin/python ] || /usr/bin/python3 -m venv .venv
env -u PYTHONPATH .venv/bin/python -m pip install -q --disable-pip-version-check -r requirements.txt
echo "Building Unitree's ROS 2 messages ..."
(
  unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
  export PATH=/usr/bin:/bin
  . /opt/ros/jazzy/setup.sh
  cd engine/ros2
  colcon --log-base build/log build --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
)
echo "Ready. Try: ./play check challenges/01-robot-sumo/examples/classic"
