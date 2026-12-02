"""Данные Gazebo и вспомогательные функции миссии."""

from dataclasses import dataclass
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
import yaml

from check_motion import Measurements as Hw07Measurements
from check_motion import (
    joint_sample,
    require_successful_outcome,
    send_goal,
    spin_until,
    wait_active_controllers,
    within_limits,
)


@dataclass(frozen=True)
class Sample:
    stamp: int
    value: float
    arrival: float


def load_contract():
    config_dir = Path(get_package_share_directory('cart_sim')) / 'config'
    return yaml.safe_load((config_dir / 'mission_contract.yaml').read_text(encoding='utf-8'))


class MissionMeasurements(Hw07Measurements):

    def __init__(self, node, contract):
        super().__init__(node, contract, contract['arm']['joint'])
        self.samples = {}

    @property
    def sim_s(self):
        return None if self.clock is None else self.clock / 1e9

    def append(self, stream, stamp, value):
        previous = self.samples.get(stream)
        if previous is not None and stamp <= previous.stamp:
            return
        if not math.isfinite(value):
            self.error = f'Неконечное измерение: {stream}'
            return
        self.samples[stream] = Sample(stamp, value, time.monotonic())

    def on_joints(self, msg):
        for part in ('base', 'arm'):
            sample = joint_sample(msg, self.scene[part]['joint'])
            if sample is not None:
                stamp, position, velocity = sample
                self.append(f'{part}_position', stamp, position)
                self.append(f'{part}_velocity', stamp, velocity)

    def fresh(self, stream, *, max_sim_s, max_wall_s):
        sample = self.samples.get(stream)
        if sample is None or self.clock is None:
            return False
        sim_age = (self.clock - sample.stamp) / 1e9
        return 0 <= sim_age <= max_sim_s and time.monotonic() - sample.arrival <= max_wall_s


def make_clients(node):
    return {
        part: ActionClient(node, FollowJointTrajectory,
                           f'/{part}_controller/follow_joint_trajectory')
        for part in ('base', 'arm')
    }


def wait_ready(node, data, clients, contract):
    timing = contract['timing']
    deadline = time.monotonic() + timing['ready_wall_s']
    wait_active_controllers(node, data, deadline)
    streams = ('world_x', 'arm_position', 'base_velocity', 'arm_velocity')

    def ready():
        return (
            all(client.server_is_ready() for client in clients.values())
            and data.clock is not None and data.clock > 0
            and all(data.fresh(key, max_sim_s=timing['max_gap_sim_s'],
                               max_wall_s=timing['max_gap_wall_s']) for key in streams)
        )

    spin_until(node, data, ready, deadline, 'Нет серверов команд или свежих измерений')
    for part, position_key in (('base', 'world_x'), ('arm', 'arm_position')):
        limits = {**timing, **contract[part]}
        if not within_limits(data.samples[position_key].value,
                             data.samples[f'{part}_velocity'].value,
                             limits['initial_position'], limits, initial=True):
            raise RuntimeError(f'{part}: нужна исходная поза в покое. Перезапусти сцену.')


def start_motion(node, data, client, target, limits, contract, wall_deadline):
    motion_config = {**contract['timing'], **limits}
    response_deadline = min(wall_deadline,
                            time.monotonic() + contract['mission']['action_reply_wall_s'])
    return send_goal(node, data, client, target, motion_config, response_deadline)


def wait_settled(node, data, handle, *, part, target, contract, wall_deadline, sim_deadline,
                 base_target=None):
    if data.clock is None:
        raise RuntimeError('Нет времени Gazebo в начале движения')

    timing = contract['timing']
    mission = contract['mission']
    limits = contract[part]
    start_stamp = data.clock
    start_wall = time.monotonic()
    reach_stamp = min(int(sim_deadline * 1e9),
                      start_stamp + int(timing['reach_timeout_sim_s'] * 1e9))
    hold_ns = int(timing['hold_sim_s'] * 1e9)
    gap_ns = int(timing['max_gap_sim_s'] * 1e9)
    result = handle.get_result_async()
    position_key = 'world_x' if part == 'base' else 'arm_position'
    velocity_key = f'{part}_velocity'
    expected = limits['initial_position'] + target if part == 'base' else target
    streams = (position_key, velocity_key)
    if base_target is not None:
        streams += ('world_x', 'base_velocity')
    last_stamp = start_stamp
    hold_start = None
    held = False
    action_ok = False

    while rclpy.ok() and time.monotonic() < wall_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if data.error:
            raise RuntimeError(data.error)
        if data.sim_s > sim_deadline:
            raise TimeoutError(f'{part}: истёк срок миссии в Gazebo')

        now = time.monotonic()
        samples = {}
        for stream in streams:
            sample = data.samples.get(stream)
            max_sim_s = mission['pose_gap_sim_s'] if stream == 'world_x' else timing['max_gap_sim_s']
            max_wall_s = mission['pose_gap_wall_s'] if stream == 'world_x' else timing['max_gap_wall_s']
            stamp = start_stamp if sample is None else sample.stamp
            arrival = start_wall if sample is None else sample.arrival
            if (data.clock - stamp) / 1e9 > max_sim_s or now - arrival > max_wall_s:
                name = 'поза базы (world_x)' if stream == 'world_x' else stream
                raise TimeoutError(f'Нет свежих измерений: {name}')
            if sample is not None:
                samples[stream] = sample

        if not action_ok and result.done():
            require_successful_outcome(result.result())
            action_ok = True

        if len(samples) == len(streams):
            stamp = samples[position_key].stamp
            if last_stamp < stamp <= data.clock and all(s.stamp == stamp for s in samples.values()):
                if stamp - last_stamp > gap_ns:
                    hold_start = None
                    held = False
                last_stamp = stamp

                if base_target is not None:
                    base = contract['base']
                    base_x = base['initial_position'] + base_target
                    if not within_limits(samples['world_x'].value,
                                         samples['base_velocity'].value, base_x, base):
                        raise RuntimeError('База вышла из допуска во время движения руки')

                in_tolerance = within_limits(samples[position_key].value,
                                             samples[velocity_key].value, expected, limits)
                if in_tolerance:
                    if hold_start is None and stamp <= reach_stamp:
                        hold_start = stamp
                    held = hold_start is not None and stamp - hold_start >= hold_ns
                else:
                    hold_start = None
                    held = False
        if hold_start is None and data.clock > reach_stamp:
            raise TimeoutError(f'{part}: цель не достигнута в срок')
        if action_ok and held and data.clock - last_stamp <= gap_ns:
            return
    raise TimeoutError(f'{part}: истёк срок ожидания в реальном времени')


def cancel_motion(node, handle, timeout_s):
    """Запрашивает отмену цели у контроллера."""
    future = handle.cancel_goal_async()
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done() or future.result() is None:
        return False
    return any(goal.goal_id == handle.goal_id for goal in future.result().goals_canceling)
