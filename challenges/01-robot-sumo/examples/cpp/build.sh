#!/usr/bin/env bash
# Builds the program. Copy this folder anywhere, but tell it where the platform is: PLATFORM=~/Robo-Rumble ./build.sh
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
platform="${PLATFORM:-$here/../../../..}"
. "$platform/engine/ros2/env.sh"
export PATH=/usr/bin:/bin
work="$(mktemp -d)"
cmake -S "$here" -B "$work" -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_PREFIX_PATH="${AMENT_PREFIX_PATH//:/;}"
cmake --build "$work"
rm -r "$work"
