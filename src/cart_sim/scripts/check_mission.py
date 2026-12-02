#!/usr/bin/env python3
"""Независимая численная проверка успешной миссии."""

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy

from check_motion import validate_target, within_limits
from mission_io import load_contract, MissionMeasurements


def parse_args(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--base', type=float, required=True)
    parser.add_argument('--arm', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    return parser.parse_args()


@contextmanager
def child_process(command):
    """Временный файл журнала исключает переполнение stdout-буфера."""
    with tempfile.TemporaryFile(mode='w+t', encoding='utf-8') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            yield process, log
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)


def mission_command(args, extra_ros_args=()):
    return ['ros2', 'run', 'cart_sim', 'run_mission.py', '--ros-args',
            '-p', f'base_target_m:={args.base}', '-p', f'arm_target_rad:={args.arm}',
            *extra_ros_args]


@dataclass(frozen=True)
class Frame:
    time_s: float
    x: float
    angle: float
    base_speed: float
    arm_speed: float


STREAMS = ('world_x', 'arm_position', 'base_velocity', 'arm_velocity')


class CheckerMeasurements(MissionMeasurements):
    """Читает оба сустава независимо от логики узла миссии."""

    def frame(self):
        if not all(key in self.samples for key in STREAMS):
            return None
        samples = [self.samples[key] for key in STREAMS]
        if any(sample.stamp != samples[0].stamp for sample in samples):
            return None
        return Frame(samples[0].stamp / 1e9, *(sample.value for sample in samples))


def require_initial_pose(frame, contract):
    base, arm = contract['base'], contract['arm']
    tolerance = contract['timing']['initial_tolerance']
    if (abs(frame.x - base['initial_position']) > tolerance
            or abs(frame.angle - arm['initial_position']) > tolerance
            or abs(frame.base_speed) > base['stopped_velocity']
            or abs(frame.arm_speed) > arm['stopped_velocity']):
        raise RuntimeError('Робот должен начинать из исходной позы и покоя')


def wait_for_initial_frame(node, data, contract):
    timing = contract['timing']
    deadline = time.monotonic() + timing['ready_wall_s']
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if data.error:
            raise RuntimeError(data.error)
        frame = data.frame()
        if (frame is not None and data.sim_s is not None
                and 0 <= data.sim_s - frame.time_s <= timing['max_gap_sim_s']
                and all(data.fresh(key, max_sim_s=timing['max_gap_sim_s'],
                                   max_wall_s=timing['max_gap_wall_s']) for key in STREAMS)):
            require_initial_pose(frame, contract)
            return frame
    raise TimeoutError('До запуска миссии не получены свежие часы, поза и скорости')


def read_events(log):
    log.seek(0)
    events = {}
    for line in log:
        if line.startswith('MISSION '):
            message = json.loads(line[len('MISSION '):])
            if message['stage'] in events:
                raise ValueError(f"Повторное событие миссии: {message['stage']}")
            events[message['stage']] = message
    return events


def validate_trace(trace, events, args, contract):
    stages = ('MOVE_BASE', 'BASE_SETTLED', 'MOVE_ARM', 'ARM_SETTLED', 'SUCCESS')
    if not all(stage in events for stage in stages):
        missing = [stage for stage in stages if stage not in events]
        raise RuntimeError(f'Нет событий миссии: {", ".join(missing)}')
    base_at, base_settled, arm_at, arm_settled, end = (
        events[stage]['sim_time'] for stage in stages
    )
    times = (base_at, base_settled, arm_at, arm_settled, end)
    if not all(isinstance(t, (int, float)) and math.isfinite(t) for t in times):
        raise RuntimeError('Миссия не записала время всех этапов')
    if sorted(times) != list(times):
        raise RuntimeError('Нарушен порядок событий миссии')
    if end - base_at > contract['mission']['total_sim_s']:
        raise TimeoutError('Миссия вышла за общий срок симуляции')

    timing = contract['timing']
    gap = timing['max_gap_sim_s']
    hold = timing['hold_sim_s']
    reach = timing['reach_timeout_sim_s']
    base, arm = contract['base'], contract['arm']
    expected_x = base['initial_position'] + args.base
    expected_angle = args.arm
    before = [f for f in trace if f.time_s <= base_at]
    if not before or base_at - before[-1].time_s > gap:
        raise TimeoutError('Нет измерения исходной позы перед командой базе')
    require_initial_pose(before[-1], contract)

    frames = [before[-1]]
    for frame in trace:
        if frame.time_s <= base_at:
            continue
        if frame.time_s - frames[-1].time_s > gap:
            raise TimeoutError('Слишком большой разрыв измерений Gazebo')
        frames.append(frame)
        if frame.time_s >= end:
            break
    if frames[-1].time_s < end:
        raise TimeoutError('Нет свежих измерений на момент завершения')

    base_start = None
    base_confirmed = None
    arm_start = None
    arm_confirmed = None
    arm_moved = None
    final_hold = []
    for frame in frames[1:]:
        now = frame.time_s
        base_ok = within_limits(frame.x, frame.base_speed, expected_x, base)
        arm_ok = within_limits(frame.angle, frame.arm_speed, expected_angle, arm)
        if base_ok:
            if base_start is None:
                base_start = now
            if base_confirmed is None and now - base_start >= hold - 1e-9:
                base_confirmed = now
        elif base_confirmed is None:
            base_start = None
        else:
            raise RuntimeError('База вышла из допуска после подтверждённой остановки')

        moved = abs(frame.angle - arm['initial_position']) > 0.02
        if moved and arm_moved is None:
            arm_moved = now
            if base_confirmed is None or now <= base_confirmed or now < arm_at:
                raise RuntimeError('Рука начала движение раньше разрешённого этапа')

        if now >= arm_at and base_ok and arm_ok:
            if arm_start is None:
                arm_start = now
            final_hold.append(frame)
            if arm_confirmed is None and now - arm_start >= hold - 1e-9:
                arm_confirmed = now
        elif arm_confirmed is None:
            arm_start = None
            final_hold.clear()
        else:
            raise RuntimeError('Итоговая поза вышла из допуска после удержания')

    if base_confirmed is None or base_confirmed > arm_at + 1e-9:
        raise RuntimeError('Руке отправили цель до подтверждённого удержания базы')
    if base_start - base_at > reach:
        raise TimeoutError('База не достигла цели в срок')
    if arm_start is None or arm_start - arm_at > reach:
        raise TimeoutError('Рука не достигла цели в срок')
    if arm_confirmed is None or arm_confirmed > end + 1e-9:
        raise RuntimeError('Успех объявлен до подтверждённого удержания обеих поз')

    return {
        'base_confirmed_sim_s': base_confirmed,
        'arm_first_motion_sim_s': arm_moved,
        'base_reach_sim_s': base_start - base_at,
        'arm_reach_sim_s': arm_start - arm_at,
        'total_sim_s': end - base_at,
        'hold_sim_s': arm_confirmed - arm_start,
        'base_x_m': final_hold[-1].x,
        'arm_angle_rad': final_hold[-1].angle,
        'max_base_error_m': max(abs(frame.x - expected_x) for frame in final_hold),
        'max_arm_error_rad': max(abs(frame.angle - expected_angle) for frame in final_hold),
        'samples': len(frames),
    }


def observe_success(node, data, process, log, args, contract, deadline, initial):
    trace = [initial]
    last_frame_wall = time.monotonic()
    events = None
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if data.error:
            raise RuntimeError(data.error)
        frame = data.frame()
        if frame is not None and frame.time_s > trace[-1].time_s:
            trace.append(frame)
            last_frame_wall = time.monotonic()
        if time.monotonic() - last_frame_wall > contract['timing']['max_gap_wall_s']:
            raise TimeoutError('Gazebo перестал присылать синхронные измерения')
        if process.poll() is None:
            continue
        if events is None:
            events = read_events(log)
            if process.returncode != 0 or 'ERROR' in events:
                reason = events.get('ERROR', {}).get('reason') or f'код {process.returncode}'
                raise RuntimeError(f'Миссия завершилась с ошибкой: {reason}')
            if 'SUCCESS' not in events:
                raise RuntimeError('Процесс завершился без события SUCCESS')
        if trace[-1].time_s >= events['SUCCESS']['sim_time']:
            return validate_trace(trace, events, args, contract)
    raise TimeoutError('Истёк таймаут проверки миссии')


def write_report(path, report):
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    path.write_text(text + '\n', encoding='utf-8')
    print(text)


def main():
    args = parse_args(__doc__)
    report = {
        'base_target_m': args.base if math.isfinite(args.base) else None,
        'arm_target_rad': args.arm if math.isfinite(args.arm) else None,
        'passed': False,
    }
    rclpy.init()
    node = rclpy.create_node('mission_checker')
    try:
        contract = load_contract()
        validate_target('base_target_m', args.base, contract['base'])
        validate_target('arm_target_rad', args.arm, contract['arm'])
        data = CheckerMeasurements(node, contract)
        initial = wait_for_initial_frame(node, data, contract)
        deadline = time.monotonic() + contract['timing']['ready_wall_s'] + contract['timing']['motion_wall_s']
        with child_process(mission_command(args)) as (process, log):
            report.update(observe_success(node, data, process, log, args, contract, deadline, initial))
        report['passed'] = True
    except (OSError, RuntimeError, ValueError, TimeoutError) as exc:
        report['error'] = str(exc)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        write_report(args.output, report)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
