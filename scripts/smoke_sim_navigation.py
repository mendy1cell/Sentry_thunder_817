#!/usr/bin/env python3
"""Send real Nav2 goals and measure stopping against LIO and Gazebo truth.

Run with sim_launch.py mode:=navigation.  The script starts and cleans up its
own temporary Gazebo truth bridge.  The default goals exercise forward/lateral
travel and a second goal after stop.
"""
import argparse
import csv
import math
import os
import signal
import time
import subprocess
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', nargs=2, type=float, action='append')
    parser.add_argument('--output', default='/tmp/sentry-navigation-regression.csv')
    parser.add_argument('--timeout', type=float, default=60)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('sim_navigation_regression')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    state = {'odom': None, 'truth': None, 'cmd': (0., 0., 0.), 'imu': None}
    origins = {}
    rows = []

    def odom(m):
        p = m.pose.pose.position
        state['odom'] = (p.x, p.y, p.z)
        origins.setdefault('odom', state['odom'])

    def truth(m):
        if m.transforms:
            # This diagnostic topic contains one moving model; its first pose
            # is the model world pose (ROS conversion omits Gazebo entity IDs).
            p = m.transforms[0].transform.translation
            state['truth'] = (p.x, p.y, p.z)
            origins.setdefault('truth', state['truth'])

    def cmd(m):
        state['cmd'] = (m.linear.x, m.linear.y, m.angular.z)

    def imu(m):
        a = m.linear_acceleration
        state['imu'] = (a.x, a.y, a.z)

    subscriptions = [
        node.create_subscription(Odometry, '/localization/odometry', odom, 10),
        node.create_subscription(TFMessage, '/world/default/dynamic_pose/info', truth, 10),
        node.create_subscription(Twist, '/cmd_vel_chassis', cmd, 10),
        node.create_subscription(Imu, '/livox/imu', imu, qos_profile_sensor_data),
    ]
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    last_sample = 0.

    def spin():
        nonlocal last_sample
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        if now-last_sample >= .05 and all(state[k] is not None for k in ('odom', 'truth', 'imu')) and node.get_clock().now().nanoseconds > 0:
            last_sample = now
            rows.append([now, node.get_clock().now().nanoseconds/1e9,
                         *state['odom'], *state['truth'], *state['cmd'], *state['imu']])

    def until(predicate, timeout):
        end = time.monotonic()+timeout
        while not predicate() and time.monotonic() < end:
            spin()
        return predicate()

    success = True
    bridge = subprocess.Popen([
        'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
        '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '--ros-args', '-r', '__node:=sim_truth_regression'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    active_handle = None
    try:
        if not until(lambda: all(state[k] is not None for k in ('odom', 'truth', 'imu')) and node.get_clock().now().nanoseconds > 0, 35):
            raise RuntimeError('missing LIO or Gazebo truth')
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError('Nav2 action server unavailable')
        print('INITIAL', state, flush=True)
        goals = args.goal or [(1., 0.), (1., 1.), (0., 0.)]
        for xy in goals:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = xy
            goal.pose.pose.orientation.w = 1.
            sent = client.send_goal_async(goal)
            if not until(sent.done, 10) or not sent.result().accepted:
                raise RuntimeError(f'goal {xy} not accepted')
            handle = sent.result()
            active_handle = handle
            result = handle.get_result_async()
            if not until(result.done, args.timeout):
                cancellation = handle.cancel_goal_async()
                until(cancellation.done, 5)
                raise RuntimeError(f'goal {xy} timed out: {state}')
            status = result.result().status
            active_handle = None
            distance = math.dist(state['odom'][:2], xy)
            print('RESULT', xy, 'status', status, 'distance', distance, flush=True)
            if status != GoalStatus.STATUS_SUCCEEDED or distance > .20:
                raise RuntimeError(f'goal {xy} failed with status {status}, distance {distance}')
            # Allow normal braking then measure five seconds of hold.
            until(lambda: math.hypot(*state['cmd'][:2]) < .001, 2)
            until(lambda: False, 0.6)  # allow physical braking before hold
            start = state['truth']
            start_row = len(rows)
            until(lambda: False, 5)
            drift = math.dist(start, state['truth'])
            max_cmd = max(math.hypot(*r[8:10]) for r in rows[start_row:])
            odom_delta = [state['odom'][i]-origins['odom'][i] for i in range(2)]
            truth_delta = [state['truth'][i]-origins['truth'][i] for i in range(2)]
            error = math.dist(odom_delta, truth_delta)
            print('HOLD', 'truth_drift', drift, 'max_cmd', max_cmd,
                  'lio_truth_delta_error', error, flush=True)
            if drift > .04 or max_cmd > .01 or error > .35:
                raise RuntimeError('stop hold or LIO/truth agreement failed')
    except Exception as exc:
        success = False
        print('FAIL', exc, flush=True)
    finally:
        # If the process is interrupted while a goal is active, cancel the
        # action before tearing down rclpy.  This avoids a late callback using
        # an invalid context and leaves Nav2 in a clean idle state.
        if active_handle is not None:
            try:
                cancellation = active_handle.cancel_goal_async()
                until(cancellation.done, 3)
            except Exception:
                pass
        try:
            os.killpg(bridge.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            bridge.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(bridge.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            bridge.wait()
        path = Path(args.output)
        with path.open('w') as output:
            writer = csv.writer(output)
            writer.writerow(['wall_time', 'sim_time', 'odom_x', 'odom_y', 'odom_z',
                             'truth_x', 'truth_y', 'truth_z', 'cmd_x', 'cmd_y',
                             'cmd_yaw', 'imu_ax', 'imu_ay', 'imu_az'])
            writer.writerows(rows)
        print('CSV', path, 'samples', len(rows), flush=True)
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
