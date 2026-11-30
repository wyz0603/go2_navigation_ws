#!/usr/bin/env python3
"""Compare the real A* node's raw and smoothed routes on synthetic voxel maps."""
import math
import subprocess
import tempfile
import time
from pathlib import Path as FilePath

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker


def maximum_turn(path):
    positions = [pose.pose.position for pose in path.poses]
    angles = []
    for a, b, c in zip(positions, positions[1:], positions[2:]):
        first = math.atan2(b.y - a.y, b.x - a.x)
        second = math.atan2(c.y - b.y, c.x - b.x)
        angles.append(abs(math.atan2(math.sin(second-first), math.cos(second-first))))
    return max(angles, default=0.0)


def main():
    rclpy.init()
    node = Node('global_smoothing_validation')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    paths, maps = {}, {}
    processes = []
    logs = []
    directory = tempfile.TemporaryDirectory(prefix='go2-global-smoothing-')
    map_pub = node.create_publisher(Marker, '/smoothing_test/occupied', latched)
    forbidden_pub = node.create_publisher(Marker, '/smoothing_test/forbidden', latched)
    start_pub = node.create_publisher(PointStamped, '/smoothing_test/start', latched)
    goal_pub = node.create_publisher(PointStamped, '/smoothing_test/goal', latched)
    pose_pub = node.create_publisher(PoseStamped, '/smoothing_test/goal_pose', latched)
    binary = FilePath(get_package_prefix('octo_planner')) / 'lib/octo_planner/jie_path_node'
    for variant in ('raw', 'smooth'):
        prefix = '/smoothing_test/' + variant
        node.create_subscription(Path, prefix + '/path',
                                 lambda msg, key=variant: paths.update({key: msg}), latched)
        node.create_subscription(Marker, prefix + '/traversable',
                                 lambda msg, key=variant: maps.update({key: msg}), latched)
        parameters = {
            'frame_id': 'world', 'octomap_topic': prefix + '/map',
            'path_topic': prefix + '/path', 'path_marker_topic': prefix + '/marker',
            'traversable_marker_topic': prefix + '/traversable',
            'start_topic': '/smoothing_test/start', 'goal_topic': '/smoothing_test/goal',
            'goal_pose_topic': '/smoothing_test/goal_pose',
            'edited_occupied_marker_topic': '/smoothing_test/occupied',
            'external_preblocked_marker_topic': '/smoothing_test/forbidden',
            'smooth_global_path': str(variant == 'smooth').lower(),
            'robot_radius': '0.25', 'require_ground_support': 'true',
            'strict_direct_ground_support': 'true', 'ground_support_depth_cells': '1',
            'enable_preblocked_costmap': 'false',
        }
        args = [str(binary), '--ros-args', '-r', '__node:=' + variant + '_path_test']
        for key, value in parameters.items():
            args.extend(['-p', f'{key}:={value}'])
        log = open(FilePath(directory.name) / (variant + '.log'), 'w')
        logs.append(log)
        processes.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT))

    def wait_for(predicate, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in processes), 'planner process exited'
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError('timed out waiting for planner output')

    try:
        wait_for(lambda: map_pub.get_subscription_count() == 2)
        for scenario in ('wall', 'unsupported_gap', 'forbidden_zone'):
            maps.clear()
            paths.clear()
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.type = Marker.CUBE_LIST
            marker.action = Marker.ADD
            marker.scale.x = marker.scale.y = marker.scale.z = 0.2
            marker.pose.orientation.w = 1.0
            for i in range(32):
                for j in range(32):
                    x, y = -3.1 + i * 0.2, -3.1 + j * 0.2
                    if scenario == 'unsupported_gap' and 0.6 < x < 1.2 and -1.2 < y < 0.8:
                        continue
                    marker.points.append(Point(x=x, y=y, z=-0.1))
            # The high boundary pillar gives the finite map free space above ground.
            for k in range(1, 9):
                marker.points.append(Point(x=3.1, y=3.1, z=-0.1 + k * 0.2))
            if scenario == 'wall':
                for x in (0.7, 0.9, 1.1):
                    for j in range(10):
                        for k in range(1, 9):
                            marker.points.append(Point(x=x, y=-1.1+j*0.2, z=-0.1+k*0.2))
            map_pub.publish(marker)
            wait_for(lambda: all(name in maps and maps[name].points for name in ('raw', 'smooth')))
            if scenario == 'forbidden_zone':
                forbidden = Marker()
                forbidden.header.frame_id = 'world'
                forbidden.points = [Point(x=x, y=-1.1+j*0.2, z=0.1)
                                    for x in (0.7, 0.9, 1.1) for j in range(10)]
                maps.clear()
                forbidden_pub.publish(forbidden)
                wait_for(lambda: all(name in maps for name in ('raw', 'smooth')))
            # Drain map-update callbacks before issuing the next request.
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            paths.clear()
            pose = PoseStamped()
            pose.header.frame_id = 'world'
            pose.pose.orientation.z = math.sin(0.7 / 2)
            pose.pose.orientation.w = math.cos(0.7 / 2)
            pose_pub.publish(pose)
            start = PointStamped()
            start.header.frame_id = 'world'
            start.point = Point(x=-1.9, y=-0.1, z=0.1)
            start_pub.publish(start)
            end = time.monotonic() + 0.3
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            goal = PointStamped()
            goal.header.frame_id = 'world'
            goal.point = Point(x=2.1, y=1.1, z=0.1)
            goal_pub.publish(goal)
            wait_for(lambda: all(name in paths and paths[name].poses for name in ('raw', 'smooth')))
            raw, smooth = paths['raw'], paths['smooth']
            assert raw.poses[0].pose.position == smooth.poses[0].pose.position
            assert raw.poses[-1].pose == smooth.poses[-1].pose
            raw_turn, smooth_turn = maximum_turn(raw), maximum_turn(smooth)
            assert smooth_turn < raw_turn * 0.8, (scenario, raw_turn, smooth_turn)
            for previous, current in zip(smooth.poses, smooth.poses[1:]):
                a, b = previous.pose.position, current.pose.position
                assert math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) <= 0.0501
                assert not (0.6 < b.x < 1.2 and -1.2 < b.y < 0.8), 'route cut through wall or gap'
                assert abs(b.z - 0.1) < 1e-5, 'route changed floor'
            print(f'PASS {scenario}: {len(raw.poses)} -> {len(smooth.poses)} points, '
                  f'max turn {math.degrees(raw_turn):.1f} -> {math.degrees(smooth_turn):.1f} deg',
                  flush=True)
    except Exception:
        for log in logs:
            log.flush()
            print(FilePath(log.name).read_text()[-4000:], flush=True)
        raise
    finally:
        for process in processes:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()
        directory.cleanup()


if __name__ == '__main__':
    main()
