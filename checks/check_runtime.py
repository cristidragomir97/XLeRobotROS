#!/usr/bin/env python3
"""Acceptance checks against an active mapping simulation; briefly moves the simulated base."""
import argparse
from collections import deque
from contextlib import contextmanager
import json
import math
import os
import signal
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import Image, CameraInfo, Imu, JointState, PointCloud2
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from scipy.spatial.transform import Rotation

from xlerobot_sim.joints import CONTROL_JOINTS


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])


def quaternion(rotation):
    return np.array([rotation.x, rotation.y, rotation.z, rotation.w])


def angle(a, b):
    return 2 * math.acos(min(1., abs(float(np.dot(quaternion(a), quaternion(b))))))


class Check(Node):
    def __init__(self):
        super().__init__('xlerobot_acceptance')
        self.messages = {}
        self.counts = {}
        self.odom_samples = {name: deque(maxlen=400) for name in ('odom', 'truth')}
        self.duplicate_tf_samples = 0
        self.tf_samples = {}
        self.clocks = deque(maxlen=400)
        self.stamps = {key: set() for key in ('rgb', 'depth', 'info', 'mapping_rgb', 'mapping_info')}
        subscriptions = [(Image, '/camera/color/image_raw', 'rgb'),
                         (Image, '/camera/mapping/image_raw', 'mapping_rgb'),
                         (Image, '/camera/aligned_depth_to_color/image_raw', 'depth'),
                         (Image, '/camera/depth_filtered/image_raw', 'filtered'),
                         (CameraInfo, '/camera/color/camera_info', 'info'),
                         (CameraInfo, '/camera/mapping/camera_info', 'mapping_info'),
                         (Imu, '/imu/data', 'imu'), (JointState, '/joint_states', 'joints'),
                         (Clock, '/clock', 'clock'), (Odometry, '/odom', 'odom'), (Odometry, '/ground_truth/odom', 'truth'),
                         (PointCloud2, '/camera/points', 'cloud'), (OccupancyGrid, '/map', 'map')]
        self.subscriptions_keepalive = []
        for kind, topic, key in subscriptions:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL) if key == 'map' else qos_profile_sensor_data
            self.subscriptions_keepalive.append(self.create_subscription(
                kind, topic, lambda msg, k=key: self.receive(k, msg), qos))
        self.tf_subscription = self.create_subscription(TFMessage, '/tf', self.receive_tf, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def receive(self, key, msg):
        self.messages[key] = msg
        self.counts[key] = self.counts.get(key, 0)+1
        if key in self.odom_samples:
            self.odom_samples[key].append((time.monotonic(), msg))
        if key == 'clock':
            self.clocks.append(seconds(msg.clock))
        if key in self.stamps:
            self.stamps[key].add((msg.header.stamp.sec, msg.header.stamp.nanosec))

    def receive_tf(self, message):
        for transform in message.transforms:
            if transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_footprint':
                ts = seconds(transform.header.stamp)
                self.duplicate_tf_samples += ts in self.tf_samples
                self.tf_samples[ts] = transform.transform
        while len(self.tf_samples) > 400:
            self.tf_samples.pop(next(iter(self.tf_samples)))

    def verify_stop(self, timeout=5.):
        # Both simulation time and wall reception time must advance. Controller
        # and clock stalls cannot satisfy this dwell with cached samples.
        baseline = previous = None
        index = time.monotonic()

        def stopped():
            nonlocal baseline, previous, index
            for received, msg in self.odom_samples['odom']:
                if received <= index:
                    continue
                index = received
                stamp = seconds(msg.header.stamp)
                pose = msg.pose.pose
                twist = msg.twist.twist
                velocity, rotation = xyz(twist.linear), xyz(twist.angular)
                if (not np.isfinite(np.r_[xyz(pose.position), quaternion(pose.orientation), velocity, rotation]).all()
                        or not self.clocks or not -.05 <= self.clocks[-1] - stamp <= .5):
                    baseline = previous = None
                    continue
                moving = np.linalg.norm(velocity) >= .02 or np.linalg.norm(rotation) >= .03
                if previous:
                    last_stamp, last_pose = previous
                    if stamp <= last_stamp:
                        if stamp < last_stamp:
                            baseline = previous = None
                        continue
                    dt = stamp - last_stamp
                    moving |= np.linalg.norm(xyz(pose.position) - xyz(last_pose.position)) / dt >= .02
                    moving |= angle(last_pose.orientation, pose.orientation) / dt >= .03
                previous = stamp, pose
                if moving:
                    baseline = None
                elif baseline is None:
                    baseline = stamp, received
                elif stamp - baseline[0] >= .2 and received - baseline[1] >= .2:
                    return True
            return False

        self.wait(stopped, timeout)

    def check_odometry(self, source):
        node_name = {'ground_truth': 'xlerobot_sim', 'wheel': 'base_controller', 'rgbd': 'odom_filter'}[source]
        publishers = self.get_publishers_info_by_topic('/odom')
        assert [owner.node_name for owner in publishers] == [node_name], publishers
        assert self.tf_samples and not self.duplicate_tf_samples
        tf_nodes = {owner.node_name for owner in self.get_publishers_info_by_topic('/tf')}
        assert node_name in tf_nodes, tf_nodes
        if source != 'ground_truth':
            return
        assert 'rgbd_odometry' not in self.get_node_names()
        assert 'odom_filter' not in self.get_node_names()
        def synchronized():
            truth = {seconds(msg.header.stamp): msg for _, msg in self.odom_samples['truth']}
            odom = {seconds(msg.header.stamp): msg for _, msg in self.odom_samples['odom']}
            common = sorted(truth.keys() & odom.keys() & self.tf_samples.keys() & set(self.clocks))
            return truth, odom, common

        self.wait(lambda: len(synchronized()[2]) >= 20, 5.)
        truth, odom, shared = synchronized()
        assert (len(shared) - 1) / (shared[-1] - shared[0]) >= 30.
        for stamp in shared:
            msg = odom[stamp]
            tf = self.tf_samples[stamp]
            pose = msg.pose.pose
            assert msg == truth[stamp]
            assert msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_footprint'
            np.testing.assert_array_equal(xyz(tf.translation), xyz(pose.position))
            np.testing.assert_array_equal(quaternion(tf.rotation), quaternion(pose.orientation))
            assert math.isclose(np.linalg.norm(quaternion(pose.orientation)), 1.0, abs_tol=1e-6)

        for first_stamp, second_stamp in zip(shared, shared[1:]):
            dt = second_stamp - first_stamp
            if dt > .04:
                continue
            before, after = odom[first_stamp], odom[second_stamp]
            p0, p1 = before.pose.pose, after.pose.pose
            r0, r1 = [Rotation.from_quat(quaternion(p.orientation)) for p in (p0, p1)]
            velocity = (r0.apply(xyz(before.twist.twist.linear)) + r1.apply(xyz(after.twist.twist.linear))) / 2
            angular = (xyz(before.twist.twist.angular) + xyz(after.twist.twist.angular)) / 2
            np.testing.assert_allclose((xyz(p1.position) - xyz(p0.position)) / dt, velocity, atol=.02)
            np.testing.assert_allclose((r0.inv() * r1).as_rotvec() / dt, angular, atol=.03)

    def wait(self, predicate, seconds=60):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            if predicate():
                return
        raise AssertionError(f'Timed out; received {self.counts}')

    def future(self, future, seconds=60):
        self.wait(future.done, seconds)
        return future.result()

    def drive(self, x, duration, *, y=0., yaw=0.):
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = x, y, yaw
        start = self.messages['truth'].header.stamp
        end_sim = start.sec+start.nanosec*1e-9+duration
        deadline = time.monotonic()+60
        while time.monotonic() < deadline:
            self.publisher.publish(command)
            rclpy.spin_once(self, timeout_sec=.02)
            now = self.messages['truth'].header.stamp
            if now.sec+now.nanosec*1e-9 >= end_sim:
                return
        raise AssertionError('Simulation failed to advance during drive')


@contextmanager
def suspended_process(executable):
    """Suspend a local simulation service while leaving its peers and ROS alive."""
    candidates = []
    for process in Path('/proc').iterdir():
        if not process.name.isdecimal():
            continue
        try:
            argv = (process / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if executable in [Path(os.fsdecode(value)).name for value in argv[:2]]:
            candidates.append(int(process.name))
    assert len(candidates) == 1, (executable, candidates)
    pid = candidates[0]
    os.kill(pid, signal.SIGSTOP)
    try:
        yield
    finally:
        os.kill(pid, signal.SIGCONT)


def check_fault_stops(node):
    node.drive(.12, .6)
    assert np.linalg.norm(xyz(node.messages['truth'].twist.twist.linear)) > .08
    with suspended_process('ros2_control_node'):
        node.verify_stop()
    print('PASS: controller manager suspended during motion; stale shared command expired')

    node.drive(0., .6, yaw=.25)
    assert np.linalg.norm(xyz(node.messages['truth'].twist.twist.angular)) > .15
    with suspended_process('sim'):
        try:
            node.verify_stop(timeout=.9)
        except AssertionError:
            pass
        else:
            raise AssertionError('Paused physics supplied evidence of a verified stop')
    node.publisher.publish(Twist())
    node.verify_stop()
    print('PASS: paused physics could not establish a stationary dwell; real feedback verified after resume')


def check_map_correction(node):
    """Use a localization pose update to distinguish map corrections from local odometry."""
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    latest = Time()
    node.wait(lambda: publisher.get_subscription_count() > 0 and 'odom' in node.messages
              and node.buffer.can_transform('map', 'base_footprint', latest))
    correction = node.buffer.lookup_transform('map', 'odom', latest).transform
    map_pose = node.buffer.lookup_transform('map', 'base_footprint', latest).transform
    before = node.messages['odom'].pose.pose
    sample_index = node.counts['odom']
    initial = PoseWithCovarianceStamped()
    initial.header.frame_id = 'map'
    initial.header.stamp = node.messages['odom'].header.stamp
    initial.pose.pose.position.x = map_pose.translation.x + .55
    initial.pose.pose.position.y = map_pose.translation.y + .2
    initial.pose.pose.orientation = map_pose.rotation
    initial.pose.covariance[0] = initial.pose.covariance[7] = .25
    initial.pose.covariance[35] = .1
    publisher.publish(initial)

    def map_shifted():
        current = node.buffer.lookup_transform('map', 'odom', latest).transform
        return np.linalg.norm(xyz(current.translation) - xyz(correction.translation)) > .2

    node.wait(map_shifted, 8.)
    node.wait(lambda: node.counts['odom'] >= sample_index + 40)
    for _, sample in node.odom_samples['odom']:
        after = sample.pose.pose
        assert np.linalg.norm(xyz(after.position) - xyz(before.position)) < .015
        assert angle(before.orientation, after.orientation) < .02
    print('PASS: RTAB-Map accepted a map correction without a discontinuity in canonical odometry')


def benchmark(node, duration, runtime):
    """Measure an idle live stack, then time physics steps on its compiled model."""
    from xlerobot_sim.model import Robot

    def cpu_usec():
        stats = Path('/sys/fs/cgroup/cpu.stat')
        if stats.is_file():
            return int(dict(line.split() for line in stats.read_text().splitlines())['usage_usec'])
        return None

    node.wait(lambda: 'truth' in node.messages)
    start = node.messages['truth']
    count = node.counts['truth']
    cpu_start = cpu_usec()
    wall_start = time.monotonic()
    node.wait(lambda: time.monotonic() - wall_start >= duration, duration + 2.)
    wall_time = time.monotonic() - wall_start
    cpu_end = cpu_usec()
    end = node.messages['truth']
    sim_time = seconds(end.header.stamp) - seconds(start.header.stamp)
    drift = np.linalg.norm(xyz(end.pose.pose.position) - xyz(start.pose.pose.position))
    yaw_drift = angle(end.pose.pose.orientation, start.pose.pose.orientation)

    robot = Robot(runtime / 'scene.mjb')
    robot.step([0., 0., 0.], 500)
    motion = [.15, 0., .2]
    tick_count = 5
    started = time.perf_counter()
    for _ in range(600):
        robot.step(motion, tick_count)
    step_ms = 1000 * (time.perf_counter() - started) / (600 * tick_count)
    print(json.dumps({
        'bodies': robot.model.nbody, 'joints': robot.model.njnt,
        'physics_step_ms': step_ms, 'real_time_factor': sim_time / wall_time,
        'odom_wall_hz': (node.counts['truth'] - count) / wall_time,
        'cpu_percent_one_core': (100e-6 * (cpu_end - cpu_start) / wall_time
                                 if cpu_start is not None and cpu_end is not None else None),
        'stationary_drift_m': drift, 'stationary_rotation_deg': math.degrees(yaw_drift),
    }, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--odometry', choices=('ground_truth', 'wheel', 'rgbd'), default='ground_truth')
    parser.add_argument('--slam', choices=('rtabmap', 'toolbox'), default='rtabmap')
    parser.add_argument('--benchmark-seconds', type=float, default=0.,
                        help='Measure an idle stack without issuing ROS motion commands')
    parser.add_argument('--fault-checks', action='store_true',
                        help='Also suspend and resume processes in this isolated simulation container')
    parser.add_argument('--map-correction', action='store_true',
                        help='Also shift the map pose in an isolated RTAB-Map localization session')
    parser.add_argument('--runtime', type=Path, default=Path('/run/xlerobot'))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Check()
    try:
        if args.benchmark_seconds > 0.:
            benchmark(node, args.benchmark_seconds, args.runtime)
            return
        node.wait(lambda: set(node.messages) >= {'rgb', 'mapping_rgb', 'depth', 'filtered', 'info', 'mapping_info', 'imu', 'joints', 'odom', 'truth', 'cloud', 'map'})
        node.wait(lambda: len(node.stamps['mapping_rgb'] & node.stamps['depth'] & node.stamps['mapping_info']) >= 3)
        rgb, depth, info = (node.messages[k] for k in ('rgb', 'depth', 'info'))
        mapping_rgb, mapping_info = (node.messages[k] for k in ('mapping_rgb', 'mapping_info'))
        assert rgb.encoding == 'rgb8' and depth.encoding == '32FC1'
        assert (rgb.width, rgb.height) == (info.width, info.height) == (640, 480)
        assert (mapping_rgb.width, mapping_rgb.height) == (depth.width, depth.height) == (mapping_info.width, mapping_info.height) == (320, 240)
        assert len(rgb.data) == rgb.width*rgb.height*3
        pixels = np.frombuffer(bytes(depth.data), dtype='<f4')
        assert np.isfinite(pixels).all() and np.count_nonzero(pixels > 0) > pixels.size*.5
        filtered = np.frombuffer(bytes(node.messages['filtered'].data), dtype='<f4')
        assert np.isfinite(filtered).all() and np.count_nonzero(filtered > 0) <= np.count_nonzero(pixels > 0)
        assert info.k[0] > 0 and mapping_info.k[0] > 0
        assert info.header.frame_id == rgb.header.frame_id == depth.header.frame_id == mapping_rgb.header.frame_id
        imu = node.messages['imu']
        assert imu.header.frame_id == 'imu_link'
        assert abs(imu.linear_acceleration.z-9.80665) < .2
        target_joint = 'Rotation_L'
        joints = node.messages['joints']
        assert set(joints.name) == set(CONTROL_JOINTS)
        assert len(joints.name) == len(joints.position) == len(joints.velocity) == len(CONTROL_JOINTS)
        assert all(math.isfinite(value) for value in (*joints.position, *joints.velocity))
        assert seconds(joints.header.stamp) > 0.
        assert node.messages['cloud'].width*node.messages['cloud'].height > 100
        # A forward-looking depth-derived laser sees fewer occupied cells at
        # spawn than the RTAB-Map grid built from the full scan and RGB-D data.
        occupied_min = 5 if args.slam == 'toolbox' else 20

        def usable_map():
            cells = np.array(node.messages['map'].data)
            return np.count_nonzero(cells >= 0) > 100 and np.count_nonzero(cells > 50) > occupied_min

        node.wait(usable_map, 20.)
        for parent, child in [('base_link', 'imu_link'), ('base_link', 'head_camera_rgb_optical_frame'),
                              ('odom', 'base_footprint'), ('map', 'odom')]:
            node.wait(lambda p=parent, c=child: node.buffer.can_transform(p, c, Time()), 30)
        assert ('/scan' in dict(node.get_topic_names_and_types())) == (args.slam == 'toolbox')
        assert any('slam_toolbox' in name for name in node.get_node_names()) == (args.slam == 'toolbox')
        node.check_odometry(args.odometry)
        print(f'PASS: metric RGB-D, IMU, TF ownership, {args.odometry} odometry and {args.slam} map')
        client = ActionClient(node, FollowJointTrajectory, '/left_arm_controller/follow_joint_trajectory')
        assert client.wait_for_server(timeout_sec=5)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [target_joint]
        point = JointTrajectoryPoint(positions=[.1])
        point.time_from_start.sec = 2
        goal.trajectory.points = [point]
        handle = node.future(client.send_goal_async(goal))
        assert handle.accepted
        outcome = node.future(handle.get_result_async())
        assert outcome.status == 4 and outcome.result.error_code == 0, outcome
        actual = node.messages['joints']
        assert abs(actual.position[actual.name.index(target_joint)]-.1) < .08
        assert seconds(actual.header.stamp) > seconds(joints.header.stamp)
        invalid = FollowJointTrajectory.Goal()
        invalid.trajectory.joint_names = ['unknown_joint']
        invalid.trajectory.points = [JointTrajectoryPoint(positions=[20.], time_from_start=point.time_from_start)]
        assert not node.future(client.send_goal_async(invalid)).accepted
        print('PASS: standard trajectory action, named partial goal and unknown-joint rejection')
        truth0 = xyz(node.messages['truth'].pose.pose.position)
        node.drive(0., .7, y=.15)
        assert np.linalg.norm(xyz(node.messages['truth'].pose.pose.position) - truth0) < .02
        estimated0 = xyz(node.messages['odom'].pose.pose.position)
        node.drive(.15, 1.5)
        truth1 = xyz(node.messages['truth'].pose.pose.position)
        estimated1 = xyz(node.messages['odom'].pose.pose.position)
        assert .13 < np.linalg.norm(truth1 - truth0) < .3
        assert abs(np.linalg.norm(estimated1 - estimated0) - np.linalg.norm(truth1 - truth0)) < .1
        node.check_odometry(args.odometry)
        # No zero command here: the stale command must expire while ROS keeps running.
        node.verify_stop()
        node.drive(-.15, 1.5)
        node.publisher.publish(Twist())
        node.verify_stop()
        print('PASS: differential forward/reverse, rejected lateral command, watchdog and explicit stop')
        if args.map_correction:
            assert args.odometry == 'ground_truth' and args.slam == 'rtabmap'
            node.odom_samples['odom'].clear()
            check_map_correction(node)
        if args.fault_checks:
            assert args.odometry == 'ground_truth', 'Fault checks require simulator-owned /odom'
            check_fault_stops(node)
        print('All live checks passed.')
    finally:
        if args.benchmark_seconds <= 0.:
            node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
