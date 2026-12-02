#!/usr/bin/env python3
"""Регрессионная проверка остановки после потери позы."""

import math
import time

import rclpy
from std_srvs.srv import SetBool

from check_motion import spin_until, validate_target
from check_mission import (
    CheckerMeasurements,
    child_process,
    mission_command,
    parse_args,
    read_events,
    wait_for_initial_frame,
    write_report,
)
from mission_io import load_contract


def inject_fault(node, data, relay, contract, deadline):
    timing = contract['timing']

    def moving():
        frame = data.frame()
        return (
            frame is not None and frame.x > 0.08 and frame.base_speed > 0.03
            and all(data.fresh(stream, max_sim_s=timing['max_gap_sim_s'],
                               max_wall_s=timing['max_gap_wall_s'])
                    for stream in ('world_x', 'base_velocity'))
        )

    spin_until(node, data, relay.service_is_ready, deadline, 'Сервис отключения позы недоступен')
    spin_until(node, data, moving, deadline, 'База не начала движение до срока внесения сбоя')
    future = relay.call_async(SetBool.Request(data=True))
    spin_until(node, data, future.done, deadline, 'Сервис отключения позы не ответил')
    response = future.result()
    if not response.success:
        raise RuntimeError(f'Сервис не отключил позу: {response.message}')
    return data.sim_s


def validate_stop_trace(trace, cancel_time, base_target, contract):
    base, arm = contract['base'], contract['arm']
    mission, timing = contract['mission'], contract['timing']
    target_x = base['initial_position'] + base_target
    stop_deadline = cancel_time + mission['stop_deadline_sim_s']
    stop = None
    max_drift = 0.0
    max_speed = 0.0
    result = None

    for frame in trace:
        if frame.x >= target_x - base['tolerance']:
            raise RuntimeError('База вошла в допуск цели после сбоя')
        if (abs(frame.angle - arm['initial_position']) > timing['initial_tolerance']
                or abs(frame.arm_speed) > arm['stopped_velocity']):
            raise RuntimeError('Рука двигалась после сбоя')
        if frame.time_s < cancel_time or result is not None:
            continue

        if abs(frame.base_speed) > base['stopped_velocity']:
            stop = None
        elif stop is None or abs(frame.x - stop.x) > mission['stop_drift_m']:
            stop = frame
            max_drift = 0.0
            max_speed = abs(frame.base_speed)
        else:
            max_drift = max(max_drift, abs(frame.x - stop.x))
            max_speed = max(max_speed, abs(frame.base_speed))

        if frame.time_s > stop_deadline + 1e-9 and (
                stop is None or stop.time_s > stop_deadline + 1e-9):
            raise RuntimeError('База не начала устойчиво стоять в срок после отмены')
        if stop is not None:
            hold = frame.time_s - stop.time_s
            if hold >= mission['stop_hold_sim_s'] - 1e-9:
                result = {
                    'cancel_sim_s': cancel_time,
                    'stop_sim_s': stop.time_s,
                    'stop_x_m': stop.x,
                    'hold_sim_s': hold,
                    'max_stop_drift_m': max_drift,
                    'max_base_speed_mps': max_speed,
                }

    if result is None:
        raise RuntimeError('Не подтверждено удержание базы после остановки')
    return result


def verify_stop(node, data, process, log, fault_time, contract, deadline, *, base_target):
    timing, mission = contract['timing'], contract['mission']
    trace = []
    last_stamp = fault_time
    last_frame_wall = time.monotonic()
    cancel_time = None
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if data.error:
            raise RuntimeError(data.error)
        frame = data.frame()
        if frame is not None and frame.time_s > last_stamp:
            if frame.time_s - last_stamp > timing['max_gap_sim_s']:
                raise TimeoutError('Пропуск измерений Gazebo после сбоя')
            trace.append(frame)
            last_stamp = frame.time_s
            last_frame_wall = time.monotonic()
        if time.monotonic() - last_frame_wall > timing['max_gap_wall_s']:
            raise TimeoutError('Нет свежих измерений Gazebo после сбоя')

        if cancel_time is None and process.poll() is not None:
            events = read_events(log)
            error = events.get('ERROR', {})
            cancel = events.get('CANCEL', {})
            if process.returncode <= 0:
                raise RuntimeError('Миссия должна завершиться с кодом ошибки')
            if ('MOVE_ARM' in events or 'SUCCESS' in events
                    or error.get('part') != 'base'
                    or error.get('reason') != 'Нет свежих измерений: поза базы (world_x)'):
                raise RuntimeError('Миссия не сообщила об ошибке потери позы базы')
            if cancel.get('part') != 'base' or cancel.get('confirmed') is not True:
                raise RuntimeError('Контроллер не подтвердил отмену цели базы')
            error_time, cancel_time = error.get('sim_time'), cancel.get('sim_time')
            if (not all(isinstance(t, (int, float)) and math.isfinite(t)
                        for t in (error_time, cancel_time))
                    or not fault_time <= error_time <= cancel_time):
                raise RuntimeError('Неверные метки времени сбоя и отмены')

        if cancel_time is not None:
            end_time = cancel_time + mission['stop_deadline_sim_s'] + mission['stop_hold_sim_s']
            if last_stamp >= end_time:
                report = validate_stop_trace(trace, cancel_time, base_target, contract)
                report.update(
                    error_sim_s=error_time,
                    reaction_sim_s=error_time - fault_time,
                    mission_exit_code=process.returncode,
                    mission_error=error['reason'],
                    cancel_confirmed=True,
                    max_arm_deviation_rad=max(
                        abs(frame.angle - contract['arm']['initial_position']) for frame in trace),
                )
                return report

    raise TimeoutError('Истёк срок проверки остановки после сбоя')


def main():
    args = parse_args(__doc__)
    report = {
        'base_target_m': args.base if math.isfinite(args.base) else None,
        'arm_target_rad': args.arm if math.isfinite(args.arm) else None,
        'passed': False,
    }
    rclpy.init()
    node = rclpy.create_node('mission_fault_checker')
    try:
        contract = load_contract()
        validate_target('base_target_m', args.base, contract['base'])
        validate_target('arm_target_rad', args.arm, contract['arm'])
        data = CheckerMeasurements(node, contract)
        wait_for_initial_frame(node, data, contract)
        relay = node.create_client(SetBool, '/cart/fault/drop_poses')
        deadline = time.monotonic() + contract['timing']['motion_wall_s']
        args_for_mission = ('-r', '/cart/ground_truth/poses:=/cart/fault/mission_poses')
        with child_process(['ros2', 'run', 'cart_sim', 'pose_relay.py']), child_process(
                mission_command(args, args_for_mission)) as (process, log):
            fault_time = inject_fault(node, data, relay, contract, deadline)
            report['fault_sim_s'] = fault_time
            report.update(verify_stop(
                node, data, process, log, fault_time, contract, deadline, base_target=args.base))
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
