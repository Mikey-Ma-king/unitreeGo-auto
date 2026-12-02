import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from unitree_api.msg import Request
from unitree_go.msg import LowState, SportModeState, WirelessController

from dp_route_navigation import (
    MAX_FORWARD_SPEED,
    MAX_SIDE_SPEED,
    MAX_YAW_SPEED,
    STATE_TIMEOUT,
    TARGET_SPEED,
    horizontal_basis,
    load_route_config,
    make_circle_route,
    make_s_route,
)
from route_control import (
    BALANCE_STAND_MODE,
    Keys,
    is_route_mode_supported,
    newly_pressed_keys,
    select_route_target,
)
from sport_client import SportClient


def calculate_pose_command(route_name, delta, forward, left):
    distance = float(np.linalg.norm(delta))
    direction_forward = float(np.dot(delta, forward) / distance)
    direction_left = float(np.dot(delta, left) / distance)
    speed = min(TARGET_SPEED, distance)
    min_forward_speed = 0.0 if route_name == "s_route" else -MAX_FORWARD_SPEED
    vx = float(
        np.clip(
            speed * direction_forward,
            min_forward_speed,
            MAX_FORWARD_SPEED,
        )
    )
    vy = float(np.clip(speed * direction_left, -MAX_SIDE_SPEED, MAX_SIDE_SPEED))
    heading_error = math.atan2(direction_left, direction_forward)
    vyaw = float(np.clip(1.5 * heading_error, -MAX_YAW_SPEED, MAX_YAW_SPEED))
    return vx, vy, vyaw


class PoseRouteNavigation(Node):
    def __init__(self, route_name, route_config):
        super().__init__(f"dp_{route_name}_pose_navigation")
        self.route_name = route_name
        self.route_config = route_config
        self.position = None
        self.quaternion = None
        self.mode = None
        self.battery_soc = 0
        self.low_state_time = 0.0
        self.sport_state_time = 0.0
        self.active = False
        self.route = None
        self.route_index = 0
        self.previous_keys = 0

        self.state_sub = self.create_subscription(
            SportModeState, "/lf/sportmodestate", self.sport_state_callback, 10
        )
        self.low_state_sub = self.create_subscription(
            LowState, "/lf/lowstate", self.low_state_callback, 10
        )
        self.js_sub = self.create_subscription(
            WirelessController, "/udp_controller", self.joystick_callback, 10
        )
        self.sport_pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.v_cmd_pub = self.create_publisher(Vector3, "/planner/v_cmd", 10)
        self.report_timer = self.create_timer(2.0, self.report)
        self.control_timer = self.create_timer(0.1, self.control_tick)

    def sport_state_callback(self, msg):
        position = np.asarray(msg.position, dtype=np.float32)
        quaternion = np.asarray(msg.imu_state.quaternion, dtype=np.float32)
        if position.shape != (3,) or not np.isfinite(position).all():
            self.get_logger().error("Ignoring invalid sport position")
            return
        try:
            horizontal_basis(quaternion)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return
        self.position = position
        self.quaternion = quaternion
        self.mode = int(msg.mode)
        self.sport_state_time = time.monotonic()

    def low_state_callback(self, msg):
        self.battery_soc = int(msg.bms_state.soc)
        self.low_state_time = time.monotonic()

    def joystick_callback(self, msg):
        self.previous_keys, pressed = newly_pressed_keys(
            msg.keys, self.previous_keys
        )

        if pressed & Keys.L1:
            self.stop("L1 stop")
        elif pressed & Keys.L2:
            if self.active:
                self.get_logger().warning("Route is already running")
            elif self.mode == BALANCE_STAND_MODE:
                self.start_route()
            else:
                self.get_logger().warning(
                    "Stand the robot in balanceStand mode before pressing L2"
                )
        elif pressed & Keys.R1:
            if self.active:
                self.stop("recovery requested")
            request = Request()
            SportClient.RecoveryStand(request)
            self.sport_pub.publish(request)
        elif pressed & Keys.R2:
            if self.active:
                self.stop("stand-down requested")
            request = Request()
            SportClient.StandDown(request)
            self.sport_pub.publish(request)

    def state_is_fresh(self):
        now = time.monotonic()
        return (
            self.position is not None
            and self.quaternion is not None
            and self.mode is not None
            and now - self.sport_state_time <= STATE_TIMEOUT
            and now - self.low_state_time <= STATE_TIMEOUT
        )

    def start_route(self):
        if not self.state_is_fresh():
            self.get_logger().error("Cannot start: waiting for fresh robot state")
            return
        try:
            if self.route_name == "circle":
                route = make_circle_route(
                    self.position,
                    self.quaternion,
                    radius=self.route_config["radius_m"],
                    direction=self.route_config["direction"],
                )
            else:
                route = make_s_route(
                    self.position,
                    self.quaternion,
                    first_turn_direction=self.route_config["first_turn_direction"],
                    bend_radius=self.route_config["bend_radius_m"],
                    turn_radius=self.route_config["turnaround_radius_m"],
                    outbound_distance=self.route_config["outbound_distance_m"],
                )
        except ValueError as exc:
            self.get_logger().error(f"Cannot create route: {exc}")
            return
        if len(route) == 0 or not np.isfinite(route).all():
            self.get_logger().error("Cannot start: generated route is invalid")
            return

        self.route = route
        self.route_index = len(route) - 1
        self.active = True
        self.get_logger().warning(
            f"Started {self.route_name} pose-following route with config "
            f"{self.route_config}; obstacle avoidance is disabled. Press L1 to stop."
        )

    def stop(self, reason):
        if self.active:
            self.get_logger().warning(f"Stopping route: {reason}")
        self.active = False
        request = Request()
        SportClient.StopMove(request)
        self.sport_pub.publish(request)
        self.v_cmd_pub.publish(Vector3())

    def report(self):
        route_state = "running" if self.active else "stopped"
        self.get_logger().info(
            f"Route: {self.route_name} ({route_state}); "
            f"robot mode: {self.mode}; battery: {self.battery_soc}%"
        )

    def advance_route(self, forward):
        target, error = select_route_target(
            self.route,
            self.route_index,
            self.position[:2],
            forward,
            search_entire_loop=self.route_name == "circle",
        )
        if target is None:
            return None, error
        if target.progress_offset > 2:
            self.get_logger().warning(
                f"Reacquired route progress by {target.progress_offset} segments"
            )
        self.route_index = target.segment_index
        return target.point, None

    def control_tick(self):
        if not self.active:
            return
        if not self.state_is_fresh():
            self.stop("robot state timed out")
            return
        if not is_route_mode_supported(self.mode):
            self.stop(f"robot entered unsupported mode {self.mode}")
            return

        try:
            forward, left = horizontal_basis(self.quaternion)
        except ValueError as exc:
            self.stop(f"invalid robot orientation: {exc}")
            return

        target, tracking_error = self.advance_route(forward)
        if target is None:
            self.stop(tracking_error)
            return

        delta = target - self.position[:2]
        distance = float(np.linalg.norm(delta))
        if distance < 1e-6:
            self.stop("route target is too close")
            return

        vx, vy, vyaw = calculate_pose_command(
            self.route_name, delta, forward, left
        )

        request = Request()
        SportClient.Move(request, vx, vy, vyaw)
        self.sport_pub.publish(request)
        self.v_cmd_pub.publish(Vector3(x=vx, y=vy, z=vyaw))


def run_pose_navigation(route_name, argv=None):
    args, route_config = load_route_config(route_name, argv)
    if args.check_config:
        print(
            f"Validated {route_name} route config from {args.config}: "
            f"{json.dumps(route_config, ensure_ascii=False, sort_keys=True)}"
        )
        return

    rclpy.init()
    node = PoseRouteNavigation(route_name, route_config)
    try:
        rclpy.spin(node)
    finally:
        if node.active:
            node.stop("navigation process exiting")
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    selector = argparse.ArgumentParser(
        add_help=False,
        description="Run a pose-following route without camera/model dependencies."
    )
    selector.add_argument("route_name", choices=("circle", "s_route"))
    selector.add_argument("route_args", nargs=argparse.REMAINDER)
    if not argv or argv[0] in ("-h", "--help"):
        print(
            "Usage: dp_route_pose_navigation.py {circle,s_route} [route options]\n"
            "Use the matching run_dp_*_auto.sh launcher for environment setup."
        )
        return
    selection = selector.parse_args(argv)
    run_pose_navigation(selection.route_name, selection.route_args)


if __name__ == "__main__":
    main(sys.argv[1:])
