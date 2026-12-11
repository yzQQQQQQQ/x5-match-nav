"""Send an operator-selected match waypoint through the X5 Nav2 action."""
import argparse
import hashlib
import json
import math
from array import array
from pathlib import Path


DIRECTORY = Path(__file__).resolve().parent


def check_map(grid, config):
    info = grid.info
    origin = info.origin.position
    orientation = info.origin.orientation
    expected = config["origin"]
    if (grid.header.frame_id != config["frame"]
            or (info.width, info.height) != (config["width"], config["height"])
            or not math.isclose(info.resolution, config["resolution"], abs_tol=1e-6)
            or any(abs(a-b) > 1e-5 for a, b in zip((origin.x, origin.y, origin.z), expected))
            or max(abs(orientation.x), abs(orientation.y), abs(orientation.z),
                   abs(abs(orientation.w)-1)) > 1e-6
            or hashlib.sha256(array("b", grid.data).tobytes()).hexdigest() != config["grid_sha256"]):
        raise RuntimeError("Active /map differs from the match map. Load the match map first.")


def approach_yaw(points):
    if len(points) < 2:
        raise RuntimeError("Nav2 returned too few path points to calculate the approach heading")
    end = points[-1]
    start = next((point for point in reversed(points[:-1])
                  if math.hypot(end.x - point.x, end.y - point.y) >= 0.35), points[0])
    dx, dy = end.x - start.x, end.y - start.y
    if math.hypot(dx, dy) < 0.001:
        raise RuntimeError("Nav2 path has no usable final approach direction")
    return math.degrees(math.atan2(dy, dx))


def run(args, config, goal_pose):
    import rclpy
    from action_msgs.msg import GoalStatus
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav2_msgs.srv import LoadMap
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.task import Future

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("x5_match_nav_cli")

    def result(future, timeout=None):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("ROS request timed out")
        return future.result()

    def service(srv, name, req):
        client = node.create_client(srv, name)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"{name} unavailable")
        return result(client.call_async(req), 8.)

    try:
        if args.command == "load":
            req = LoadMap.Request(map_url=str(DIRECTORY/"maps"/"wheeltec_map.yaml"))
            response = service(LoadMap, "/map_server/load_map", req)
            if response.result != LoadMap.Response.RESULT_SUCCESS:
                raise RuntimeError(f"Map server load result {response.result}")
            check_map(response.map, config)
            print("Match map loaded. Set the initial pose in RViz before navigation.")
            return

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        active_map = Future()

        def receive_map(msg):
            if not active_map.done():
                active_map.set_result(msg)

        node.create_subscription(OccupancyGrid, "/map", receive_map, qos)
        check_map(result(active_map, 5.), config)
        for name in ("amcl", "bt_navigator"):
            state = service(GetState, f"/{name}/get_state", GetState.Request()).current_state
            if state.id != State.PRIMARY_STATE_ACTIVE:
                raise RuntimeError(f"{name} is {state.label}. Check Nav2 and localization.")
        print("Match map verified. AMCL and Nav2 are active.", flush=True)
        if args.command == "status":
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = config["frame"]
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        x, y, yaw = goal_pose
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        planning_yaw = math.radians(yaw if yaw is not None else 0.0) / 2
        goal.pose.pose.orientation.z = math.sin(planning_yaw)
        goal.pose.pose.orientation.w = math.cos(planning_yaw)
        if yaw is None or args.plan_only:
            planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
            if not planner.wait_for_server(timeout_sec=5.):
                raise RuntimeError("/compute_path_to_pose unavailable")
            request = ComputePathToPose.Goal()
            request.goal = goal.pose
            request.use_start = False
            planning = result(planner.send_goal_async(request), 5.)
            if not planning.accepted:
                raise RuntimeError("Nav2 rejected the planning request")
            planned = result(planning.get_result_async(), 15.)
            if planned.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f"Nav2 planning status {planned.status}")
            path = [item.pose.position for item in planned.result.path.poses]
            if not path or math.hypot(path[-1].x - x, path[-1].y - y) > 0.25:
                raise RuntimeError("Nav2 path endpoint differs from the requested waypoint")
            if yaw is None:
                if math.hypot(path[0].x - x, path[0].y - y) <= 0.25:
                    print(f"Current position is within 0.25 m of {args.command}", flush=True)
                    return
                yaw = approach_yaw(path)
                half_yaw = math.radians(yaw) / 2
                goal.pose.pose.orientation.z = math.sin(half_yaw)
                goal.pose.pose.orientation.w = math.cos(half_yaw)
            length = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(path, path[1:]))
            print(f"Planned {args.command}: {length:.2f} m, arrival yaw={yaw:.1f} deg", flush=True)
            if args.plan_only:
                return
            goal.pose.header.stamp = node.get_clock().now().to_msg()

        action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        if not action.wait_for_server(timeout_sec=5.):
            raise RuntimeError("/navigate_to_pose unavailable")
        print(f"Sending {args.command}: x={x:.2f} m, y={y:.2f} m, yaw={yaw:g} deg", flush=True)
        pending = action.send_goal_async(goal)
        handle = None
        try:
            handle = result(pending)
            if not handle.accepted:
                raise RuntimeError("Nav2 rejected the goal")
            finished = result(handle.get_result_async())
        except KeyboardInterrupt:
            if handle is None:
                handle = result(pending, 5.)
            if handle.accepted:
                cancelled = result(handle.cancel_goal_async(), 5.)
                if cancelled.goals_canceling:
                    final = result(handle.get_result_async(), 10.)
                    print(f"Nav2 terminal status {final.status}", flush=True)
                else:
                    print("Nav2 did not acknowledge cancellation", flush=True)
            raise
        if finished.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"Nav2 terminal status {finished.status}")
        print(f"Arrived: {args.command}", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    config = json.loads((DIRECTORY/"match.json").read_text(encoding="utf-8"))
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="command", required=True)
    modes.add_parser("status")
    modes.add_parser("load")
    for name in ("work", "home"):
        goal = modes.add_parser(name)
        goal.add_argument("--yaw-deg", type=float, default=config.get(f"{name}_yaw_deg"),
                          help="Override the arrival heading in degrees")
        preview = goal.add_mutually_exclusive_group()
        preview.add_argument("--preview", action="store_true", help="Print the configured waypoint")
        preview.add_argument("--plan-only", action="store_true", help="Compute a path with Nav2")
    args = parser.parse_args()
    goal_pose = None
    if args.command in config["goals"]:
        yaw = args.yaw_deg
        if yaw is not None and (not math.isfinite(yaw) or not -180 <= yaw <= 180):
            parser.error("--yaw-deg must be finite and between -180 and 180")
        goal_pose = (*config["goals"][args.command], yaw)
        if args.preview:
            preview = dict(frame=config["frame"], x=goal_pose[0], y=goal_pose[1], yaw_deg=yaw)
            if yaw is None:
                preview["heading"] = "path_approach"
            print(preview)
            return 0
    try:
        run(args, config, goal_pose)
    except KeyboardInterrupt:
        return 130
    except RuntimeError as exc:
        parser.exit(1, f"{exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
