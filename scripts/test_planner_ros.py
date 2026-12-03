#!/usr/bin/env python3
"""Exercise the installed planner with synthetic scans and a stationary TF tree."""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path as PathMessage
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rubber_control_msgs.msg import ConeTrajectory
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64
from tf2_ros import StaticTransformBroadcaster


def scan_ranges(centers):
    ranges = []
    for i in range(720):
        angle = -math.pi + i * 2 * math.pi / 720
        distance = math.inf
        for x, y in centers:
            projection = x * math.cos(angle) + y * math.sin(angle)
            discriminant = projection**2 - x*x - y*y + .04**2
            if projection > 0 and discriminant >= 0:
                distance = min(distance, projection - math.sqrt(discriminant))
        ranges.append(distance)
    return ranges


def main():
    root = Path(__file__).resolve().parents[1]
    rclpy.init()
    node = rclpy.create_node('centerline_integration_test')
    received = {'trajectory': [], 'path': [], 'speed': []}
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions = [
        node.create_subscription(ConeTrajectory, '/rubber_cone/trajectory',
                                 received['trajectory'].append, qos),
        node.create_subscription(PathMessage, '/planning/cone_centerline',
                                 received['path'].append, 10),
        node.create_subscription(Float64, '/planning/cone_speed_ref',
                                 received['speed'].append, 10),
    ]
    publisher = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    reset = node.create_publisher(Bool, '/mission/course_reset', 1)
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child in [('odom', 'base_link'), ('base_link', 'laser')]:
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.transform.rotation.w = 1.0
        transforms.append(tf)
    broadcaster.sendTransform(transforms)

    def wait_for(predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise AssertionError('Timed out; states: ' + repr([
            (m.state, m.stop_reason) for m in received['trajectory'][-8:]]))

    def clear():
        for values in received.values():
            values.clear()

    def send(centers):
        # Respect the default 20 Hz input throttle.
        time.sleep(.06)
        clear()
        scan = LaserScan()
        scan.header.frame_id = 'laser'
        scan.header.stamp = node.get_clock().now().to_msg()
        scan.angle_min = -math.pi
        scan.angle_increment = 2 * math.pi / 720
        scan.angle_max = scan.angle_min + 719 * scan.angle_increment
        scan.range_min, scan.range_max = .15, 10.0
        scan.ranges = scan_ranges(centers)
        publisher.publish(scan)
        wait_for(lambda: any(m.path.header.stamp == scan.header.stamp
                             for m in received['trajectory']))
        return next(m for m in received['trajectory'] if m.path.header.stamp == scan.header.stamp)

    checks = []
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen([
            str(root / 'install_cpp/rubber_cone_cpp/lib/rubber_cone_cpp/cone_node')
        ], stdout=log, stderr=subprocess.STDOUT)
        try:
            wait_for(lambda: publisher.get_subscription_count() == 1 and
                     reset.get_subscription_count() == 1 and bool(received['trajectory']))
            # DDS discovery and the latched static transforms settle independently.
            until = time.monotonic() + .3
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)
            cones = [(.6, -.4), (.6, .4), (1.05, -.4), (1.05, .4)]
            current = send(cones)
            assert current.state == 'CURRENT' and len(current.path.poses) >= 2
            assert current.path.header.frame_id == 'laser'
            assert current.valid_until.sec * 10**9 + current.valid_until.nanosec > (
                current.path.header.stamp.sec * 10**9 + current.path.header.stamp.nanosec)
            wait_for(lambda: any(p.header.stamp == current.path.header.stamp
                                 for p in received['path']) and
                     any(abs(s.data - .3) < 1e-9 for s in received['speed']))
            path = next(p for p in received['path'] if p.header.stamp == current.path.header.stamp)
            assert path == current.path
            checks.append('CURRENT path, frame, expiry and mux outputs')

            stopped = send([(.6, -.4)])
            assert stopped.state == 'STOP' and not stopped.path.poses
            assert stopped.stop_reason == 'arc_gate_insufficient_cones'
            wait_for(lambda: any(not p.poses for p in received['path']) and
                     any(s.data == 0 for s in received['speed']))
            checks.append('Single arc blocks planning and clears mux outputs')

            resumed = send(cones)
            assert resumed.state == 'CURRENT' and resumed.sequence > stopped.sequence
            checks.append('Planning resumes after gate reopens')
            clear()
            reset.publish(Bool(data=True))
            wait_for(lambda: any(m.stop_reason == 'course_reset' for m in received['trajectory']))
            reset_result = next(m for m in received['trajectory'] if m.stop_reason == 'course_reset')
            assert reset_result.epoch > resumed.epoch
            assert reset_result.state == 'STOP' and not reset_result.path.poses
            checks.append('Course reset invalidates output and advances epoch')

            assert send(cones).state == 'CURRENT'
            wait_for(lambda: any(m.state == 'STOP' for m in received['trajectory']), timeout=2)
            wait_for(lambda: received['speed'] and received['speed'][-1].data == 0)
            checks.append('Input timeout stops output')
            print(json.dumps({'passed': True, 'checks': checks}, indent=2))
        except Exception:
            log.seek(0)
            print(log.read())
            raise
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
