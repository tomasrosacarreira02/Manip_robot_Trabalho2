#!/usr/bin/env bash
# Open a course scene in Isaac Sim and press Play.
#
# The course simulator is independent of any other Bravo 7 set-up on this PC:
#   - its own scenes and arm model (simulator/course_scene*.usda, simulator/assets/)
#   - its own ROS 2 topics: /course/bravo7/joint_commands (sensor_msgs/JointState, input)
#                           /course/bravo7/joint_states   (sensor_msgs/JointState, output)
#                           /tf                           (pose base_link -> tcp of the dummy tool)
#   - its own ROS 2 domain (ROS_DOMAIN_ID=42): use the same value in every terminal that talks to it.
#
# Usage: ./run_sim.sh          test scene, without the table (course_scene_free.usda)
#        ./run_sim.sh pick     pick-and-place scene, with the table (course_scene.usda)
# ISAACSIM_PATH defaults to ~/isaacsim-6.2 (5.1 crashes at start-up on this GPU).
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim-6.2}"

case "${1:-free}" in
    free) SCENE="$HERE/course_scene_free.usda" ;;
    pick) SCENE="$HERE/course_scene.usda" ;;
    *) echo "usage: $0 [free|pick]" >&2; exit 1 ;;
esac

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42

exec "$ISAACSIM_PATH/isaac-sim.sh" --exec "$HERE/open_and_play.py $SCENE"
