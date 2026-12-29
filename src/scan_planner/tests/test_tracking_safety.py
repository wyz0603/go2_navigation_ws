#!/usr/bin/env python3
"""Exercise the real navigation chain with a lagged planar robot model."""
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path as FilePath

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster


def main():
    rclpy.init()
    node = Node('tracking_safety_test')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    path_pub = node.create_publisher(Path, '/jie/planned_path', latched)
    cloud_pub = node.create_publisher(PointCloud2, '/go2/obstacle_points', qos_profile_sensor_data)
    odom_pub = node.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
    start_pub = node.create_publisher(Bool, '/jie/start_navigation', 10)
    broadcaster = TransformBroadcaster(node)
    command, active = [0., 0.], []
    node.create_subscription(Twist, '/cmd_vel', lambda m: command.__setitem__(slice(None),
                             [m.linear.x, m.angular.z]), 1)
    node.create_subscription(Bool, '/jie/controller_active', lambda m: active.append(m.data), latched)
    processes, logs = [], []
    log_directory = FilePath(tempfile.mkdtemp(prefix='go2-tracking-safety-'))
    for package, executable, parameters in [
        ('scan_planner', 'scan_local_planner', {
            'lookahead_distance': '1.8', 'safety_margin': '0.20', 'cmd_vel_request_topic': '/cmd_vel_nav_requested'}),
        ('octo_planner', 'go2_path_follower', {
            'path_topic': '/jie/planned_path', 'local_path_topic': '/scan/local_path',
            'start_navigation_topic': '/jie/start_navigation', 'stop_navigation_topic': '/jie/stop_navigation',
            'controller_active_topic': '/jie/controller_active', 'cmd_vel_topic': '/cmd_vel_nav_requested',
            'map_frame': 'world', 'base_frame': 'base', 'robot_center_offset_x': '0.0',
            'enable_tracking_debug_view': 'false', 'enable_lateral_motion': 'false',
            'lookahead_distance': '1.8', 'linear_gain': '1.8', 'heading_gain': '1.2',
            'cross_track_angular_gain': '0.5', 'max_linear_speed': '0.6', 'max_angular_speed': '0.6',
            'goal_position_tolerance': '0.12', 'goal_yaw_tolerance': '0.2'}),
        ('go2_rl_controller', 'command_mux', {}),
    ]:
        args = [str(FilePath(get_package_prefix(package)) / 'lib' / package / executable), '--ros-args']
        for key, value in parameters.items():
            args += ['-p', f'{key}:={value}']
        log = open(log_directory / f'{executable}.log', 'w')
        logs.append(log)
        processes.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT))

    # Finite block crossing the nominal route, sampled around its boundary.
    obstacles = []
    for i in range(21):
        d = i * 0.05
        obstacles += [(1.3 + d, -0.5, 0.35), (1.3 + d, 0.5, 0.35),
                      (1.3, -0.5 + d, 0.35), (2.3, -0.5 + d, 0.35)]
    reconnect = '--blocked-reconnection' in sys.argv
    x = y = yaw = velocity = yaw_rate = 0.0
    goal_x, goal_y = 4.0, 0.0
    if reconnect:
        x, y, yaw = 0.068, 0.298, -0.518
        goal_x, goal_y = -0.7, -2.2
        obstacles = []
        for i in range(41):
            obstacles += [(-1.1 + i * 0.02, -0.12, 0.5),
                          (-0.35, -0.12 - i * 0.025, 0.5)]
    last_cloud = 0.0
    minimum_clearance = float('inf')
    maximum_detour = 0.0
    dt = 0.025

    def step():
        nonlocal x, y, yaw, velocity, yaw_rate, last_cloud, minimum_clearance, maximum_detour
        for process in processes:
            assert process.poll() is None, f'node exited: {process.args[0]}'
        # Simulate gait/controller lag; requested velocity is not instantaneous.
        velocity += (command[0] - velocity) * (1.0 - math.exp(-dt / 0.2))
        yaw_rate += (command[1] - yaw_rate) * (1.0 - math.exp(-dt / 0.25))
        mid_yaw = yaw + yaw_rate * dt / 2
        x += math.cos(mid_yaw) * velocity * dt
        y += math.sin(mid_yaw) * velocity * dt
        yaw += yaw_rate * dt
        for sign in (-1, 1):
            cx, cy = x + sign * 0.15 * math.cos(yaw), y + sign * 0.15 * math.sin(yaw)
            clearance = min(math.hypot(cx - ox, cy - oy) for ox, oy, _ in obstacles)
            minimum_clearance = min(minimum_clearance, clearance)
            assert clearance >= 0.40, f'robot lost obstacle clearance at {(x, y)}'
        maximum_detour = max(maximum_detour, abs(y))
        stamp = node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header = Header(stamp=stamp, frame_id='world')
        transform.child_frame_id = 'base'
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.translation.z = 0.35
        transform.transform.rotation.z, transform.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        broadcaster.sendTransform(transform)
        odom = Odometry(header=transform.header, child_frame_id='base')
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = x, y, 0.35
        odom.pose.pose.orientation = transform.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = velocity, yaw_rate
        odom_pub.publish(odom)
        if time.monotonic() - last_cloud >= 0.09:
            cloud_pub.publish(point_cloud2.create_cloud_xyz32(transform.header, obstacles))
            last_cloud = time.monotonic()
        rclpy.spin_once(node, timeout_sec=0.001)
        time.sleep(dt)

    try:
        mux = node.create_client(SetBool, '/go2/set_navigation')
        assert mux.wait_for_service(timeout_sec=5.0)
        selected = mux.call_async(SetBool.Request(data=True))
        for _ in range(80):
            step()
        assert selected.done() and selected.result().success
        path = Path(header=Header(stamp=node.get_clock().now().to_msg(), frame_id='world'))
        for i in range(81):
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.z, pose.pose.orientation.w = i * 0.05, 0.35, 1.0
            if reconnect:
                # The nearest global point is across the L corner; the robot
                # must first go around a free side before reconnecting.
                pose.pose.position.x = goal_x
                pose.pose.position.y = 1.8 - i * 0.05
                pose.pose.orientation.z, pose.pose.orientation.w = -math.sqrt(0.5), math.sqrt(0.5)
            path.poses.append(pose)
        path_pub.publish(path)
        for _ in range(12):
            step()
        start_pub.publish(Bool(data=True))
        seen_active = False
        deadline, report = time.monotonic() + 90, time.monotonic() + 10
        while time.monotonic() < deadline:
            step()
            seen_active = seen_active or any(active)
            if seen_active and not active[-1]:
                break
            if time.monotonic() > report:
                print(f'PROGRESS x={x:.2f} y={y:.2f} cmd={command}', flush=True)
                report = time.monotonic() + 10
        assert seen_active and not active[-1], f'goal not completed at {(x, y)}; logs={log_directory}'
        assert math.hypot(x - goal_x, y - goal_y) < 0.2
        assert maximum_detour > 0.5
        for _ in range(20):
            step()
        assert abs(command[0]) + abs(command[1]) < 1e-6
        print(f'PASS {"blocked reconnection" if reconnect else "lagged tracking"} avoids collision and arrives; clearance={minimum_clearance:.3f}, '
              f'detour={maximum_detour:.3f}', flush=True)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=5)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
