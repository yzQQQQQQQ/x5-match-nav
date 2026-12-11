#!/usr/bin/env bash
set -eo pipefail
nav_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
map_yaml="$nav_dir/maps/wheeltec_map.yaml"
nav_ws="${MATCH_NAV_WS:-$HOME/nav2_ws}"
case "${1:-help}" in
    help|-h|--help)
        echo "Usage: bash match_nav.sh start|localize|nav|load|status|{work|home} [--yaw-deg DEG] [--preview|--plan-only]"
        exit 0
        ;;
esac

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-46}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
cyclone="$HOME/wg/em_ros2_ws/src/cyclonedds_x5.xml"
if [[ "$RMW_IMPLEMENTATION" == rmw_cyclonedds_cpp && -z "${CYCLONEDDS_URI:-}" && -f "$cyclone" ]]; then
    export CYCLONEDDS_URI="file://$cyclone"
fi
source /opt/ros/humble/setup.bash
source "$nav_ws/install/setup.bash"

case "$1" in
    start) exec bash "$nav_ws/start_patrol_one_click.sh" "$map_yaml" ;;
    localize) exec ros2 launch em_robot_navigation localization.launch.py "map:=$map_yaml" ;;
    nav) exec ros2 launch em_robot_navigation navigation.launch.py ;;
    load|status|work|home) exec /usr/bin/python3 "$nav_dir/match_nav.py" "$@" ;;
    *) echo "Unknown command $1" >&2; exit 2 ;;
esac
