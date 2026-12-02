#!/usr/bin/env python3
"""Проверить движение и удержание цели по измерениям Gazebo."""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motion', choices=('base', 'arm'), required=True)
    parser.add_argument('--target', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    return parser.parse_args()


def validate_target(name, value, contract):
    if not math.isfinite(value):
        raise ValueError(f'{name}: цель должна быть конечным числом')
    low, high = contract['target_min'], contract['target_max']
    if not low <= value <= high:
        raise ValueError(f'{name}: допустимая цель [{low}, {high}] {contract["unit"]}')


def within_limits(position, velocity, expected, contract, *, initial=False):
    tolerance = contract['initial_tolerance' if initial else 'tolerance']
    return (abs(position - expected) <= tolerance
            and abs(velocity) <= contract['stopped_velocity'])


def joint_sample(msg, joint):
    if joint not in msg.name:
        return None
    index = msg.name.index(joint)
    if index >= len(msg.position) or index >= len(msg.velocity):
        return None
    return stamp_ns(msg.header.stamp), msg.position[index], msg.velocity[index]


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class Measurements:
    def __init__(self, node, scene, joint):
        self.clock = None
        self.error = None
        self.positions = deque()
        self.velocities = deque()
        self.last = {}
        self.scene = scene
        self.joint = joint
        for message, topic, callback in (
            (Clock, '/clock', self.on_clock),
            (TFMessage, '/cart/ground_truth/poses', self.on_pose),
            (JointState, '/cart/ground_truth/joint_states', self.on_joints),
        ):
            node.create_subscription(message, topic, callback, qos_profile_sensor_data)

    def on_clock(self, msg):
        stamp = stamp_ns(msg.clock)
        if self.clock is not None and stamp < self.clock:
            self.error = 'Время симуляции сбросилось во время проверки'
        self.clock = stamp

    def append(self, stream, stamp, value):
        if not math.isfinite(value):
            self.error = f'Неконечное измерение: {stream}'
            return
        previous = self.last.get(stream)
        if previous is not None and stamp <= previous[0]:
            return
        self.last[stream] = (stamp, value, time.monotonic())
        if stream == 'velocity':
            self.velocities.append((stamp, value))
        else:
            self.positions.append((stamp, value, stream))

    def on_joints(self, msg):
        sample = joint_sample(msg, self.joint)
        if sample is not None:
            stamp, position, velocity = sample
            self.append('joint', stamp, position)
            self.append('velocity', stamp, velocity)

    def on_pose(self, msg):
        world, model = self.scene['world'], self.scene['model']
        link = f'{model}/{self.scene["base"]["measured_link"]}'
        edges = {(t.header.frame_id, t.child_frame_id): t for t in msg.transforms}
        root, base = edges.get((world, model)), edges.get((model, link))
        if root is None or base is None:
            return
        stamp = stamp_ns(base.header.stamp)
        if stamp != stamp_ns(root.header.stamp):
            return
        p, q = base.transform.translation, root.transform.rotation

        offset = ((1 - 2 * (q.y*q.y + q.z*q.z)) * p.x
                  + 2 * (q.x*q.y - q.z*q.w) * p.y
                  + 2 * (q.x*q.z + q.y*q.w) * p.z)
        self.append('world_x', stamp, root.transform.translation.x + offset)


def spin_until(node, data, predicate, deadline, error):
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if data.error:
            raise RuntimeError(data.error)
        if predicate():
            return
    raise TimeoutError(error)


def wait_active_controllers(node, data, deadline):
    manager = node.create_client(ListControllers, '/controller_manager/list_controllers')
    required = {'base_controller', 'arm_controller', 'joint_state_broadcaster'}
    try:
        spin_until(node, data, manager.service_is_ready, deadline, 'Нет сервиса контроллеров')
        while True:
            request = manager.call_async(ListControllers.Request())
            spin_until(node, data, request.done, deadline, 'Нет ответа от менеджера контроллеров')
            active = {c.name for c in request.result().controller if c.state == 'active'}
            if required <= active:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_client(manager)

def wait_for_ready(node, data, action, contract, position_stream, deadline):
    wait_active_controllers(node, data, deadline)

    def ready():
        now = time.monotonic()
        return (action.server_is_ready() and data.clock is not None and data.clock > 0
                and all(stream in data.last
                        and now - data.last[stream][2] <= contract['max_gap_wall_s']
                        and 0 <= data.clock - data.last[stream][0] <= contract['max_gap_sim_s'] * 10**9
                        for stream in (position_stream, 'joint', 'velocity')))

    spin_until(node, data, ready, deadline, 'Нет контроллера, /clock или свежих измерений Gazebo')
    if (abs(data.last[position_stream][1] - contract['initial_position']) > contract['initial_tolerance']
            or abs(data.last['joint'][1]) > contract['initial_tolerance']
            or abs(data.last['velocity'][1]) > contract['stopped_velocity']):
        raise RuntimeError('Начальная поза не нулевая или сустав движется. Перезапусти сцену.')


def send_goal(node, data, action, target, contract, deadline):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [contract['joint']]
    point = JointTrajectoryPoint(positions=[target], velocities=[0.0])
    point.time_from_start.sec = contract['trajectory_sim_s']
    goal.trajectory.points = [point]
    future = action.send_goal_async(goal)
    spin_until(node, data, future.done, deadline, 'Контроллер не подтвердил получение цели')
    active = future.result()
    if not active.accepted:
        raise RuntimeError('Контроллер отклонил цель')
    return active


def require_successful_outcome(outcome):
    if (outcome.status != GoalStatus.STATUS_SUCCEEDED
            or outcome.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
        raise RuntimeError(f'Контроллер завершил цель с ошибкой: {outcome.result.error_string}')


def observe_motion(node, data, result, contract, stream, report, deadline):
    start = data.clock
    expected = report['expected']
    gap = contract['max_gap_sim_s'] * 10**9
    last_stamp = start
    data.positions.clear()
    data.velocities.clear()
    hold_start = None
    positions = deque()
    hold_samples = 0
    action_ok = False

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if data.error:
            raise RuntimeError(data.error)
        if result.done() and not action_ok:
            outcome = result.result()
            report['action_status'] = outcome.status
            report['action_error_code'] = outcome.result.error_code
            require_successful_outcome(outcome)
            action_ok = True

        while data.positions:
            stamp, value, source = data.positions.popleft()
            if source == stream and stamp > start:
                positions.append((stamp, value))
        while positions and data.velocities:
            stamp, value = positions[0]
            velocity_stamp, velocity = data.velocities[0]
            if velocity_stamp < stamp:
                data.velocities.popleft()
                continue
            positions.popleft()
            if velocity_stamp > stamp:
                continue
            data.velocities.popleft()
            if stamp - last_stamp > gap:
                raise TimeoutError('Пропуск измерений во времени симуляции')
            last_stamp = stamp
            report['samples'] += 1
            report['last_measured'] = value
            elapsed = (stamp - start) / 10**9
            within = within_limits(value, velocity, expected, contract)
            if hold_start is None:
                if elapsed > contract['reach_timeout_sim_s']:
                    raise TimeoutError('Цель не достигнута вовремя')
                if within:
                    hold_start = stamp
                    report['reach_sim_s'] = elapsed
            if hold_start is not None:
                if not within:
                    raise RuntimeError('Положение или скорость вышли за допуск при удержании')
                hold_samples += 1
                report['measured_min'] = min(report.get('measured_min', value), value)
                report['measured_max'] = max(report.get('measured_max', value), value)
                report['max_error'] = max(report.get('max_error', 0.0), abs(value - expected))
                report['max_abs_velocity'] = max(report.get('max_abs_velocity', 0.0), abs(velocity))
                report['hold_sim_s'] = (stamp - hold_start) / 10**9
                if action_ok and report['hold_sim_s'] >= contract['hold_sim_s']:
                    report['hold_samples'] = hold_samples
                    return

        for key in (stream, 'velocity'):
            if time.monotonic() - data.last[key][2] > contract['max_gap_wall_s']:
                raise TimeoutError(f'Нет свежих измерений: {key}')
        if data.clock - last_stamp > gap:
            raise TimeoutError('Нет синхронной пары положения и скорости')
    raise TimeoutError('Истёк таймаут реального времени, проверь /clock и симуляцию')


def main():
    args = parse_args()
    report = {'motion': args.motion, 'target': args.target if math.isfinite(args.target) else None,
              'passed': False, 'samples': 0}
    node = None
    active = None
    try:
        path = Path(get_package_share_directory('cart_sim')) / 'config' / 'motion_contract.yaml'
        scene = yaml.safe_load(path.read_text(encoding='utf-8'))
        contract = {**scene['timing'], **scene[args.motion]}
        validate_target('target', args.target, contract)
        expected = contract['initial_position'] + args.target
        report.update(expected=expected, unit=contract['unit'], tolerance=contract['tolerance'])
        rclpy.init()
        node = rclpy.create_node('cart_motion_check')
        data = Measurements(node, scene, contract['joint'])
        stream = 'world_x' if args.motion == 'base' else 'joint'
        action = ActionClient(node, FollowJointTrajectory,
                              f'/{args.motion}_controller/follow_joint_trajectory')
        wait_for_ready(node, data, action, contract, stream,
                       time.monotonic() + contract['ready_wall_s'])
        deadline = time.monotonic() + contract['motion_wall_s']
        active = send_goal(node, data, action, args.target, contract,
                           min(deadline, time.monotonic() + contract['ready_wall_s']))
        observe_motion(node, data, active.get_result_async(), contract, stream, report, deadline)
        report['passed'] = True
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
    finally:
        if node is not None:
            if active is not None and not report['passed'] and rclpy.ok():
                cancel = active.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=1.0)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        rendered = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
        args.output.write_text(rendered + '\n', encoding='utf-8')
        print(rendered)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
