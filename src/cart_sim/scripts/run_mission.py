#!/usr/bin/env python3
"""Узел миссии каретки."""

import json
import time

import rclpy

from check_motion import validate_target
from mission_io import (
    cancel_motion,
    load_contract,
    make_clients,
    MissionMeasurements,
    start_motion,
    wait_ready,
    wait_settled,
)


def emit(stage, data, **details):
    message = {'stage': stage, 'sim_time': data.sim_s, **details}
    print('MISSION ' + json.dumps(message, ensure_ascii=False), flush=True)


def execute_mission(node, contract, targets):
    data = MissionMeasurements(node, contract)
    clients = make_clients(node)
    active = None
    part = None
    try:
        emit('WAIT_READY', data, targets=targets)
        wait_ready(node, data, clients, contract)
        wall_deadline = time.monotonic() + contract['timing']['motion_wall_s']
        sim_deadline = data.sim_s + contract['mission']['total_sim_s']

        for part in ('base', 'arm'):
            emit(f'MOVE_{part.upper()}', data, target=targets[part])
            active = start_motion(
                node, data, clients[part], targets[part], contract[part], contract, wall_deadline)
            wait_settled(
                node, data, active, part=part, target=targets[part],
                contract=contract, wall_deadline=wall_deadline, sim_deadline=sim_deadline,
                base_target=targets['base'] if part == 'arm' else None,
            )
            active = None
            emit(f'{part.upper()}_SETTLED', data)

        emit('SUCCESS', data)
        return 0
    except (RuntimeError, TimeoutError, KeyboardInterrupt) as exc:
        reason = str(exc) or type(exc).__name__
        emit('ERROR', data, part=part, reason=reason)
        if active is not None:
            try:
                confirmed = cancel_motion(node, active, contract['mission']['cancel_wall_s'])
                emit('CANCEL', data, part=part, confirmed=confirmed)
            except (RuntimeError, TimeoutError) as cancel_error:
                emit('CANCEL', data, part=part, confirmed=False, reason=str(cancel_error))
        return 1


def main():
    rclpy.init()
    node = rclpy.create_node('cart_mission')
    try:
        contract = load_contract()
        node.declare_parameter('base_target_m', float('nan'))
        node.declare_parameter('arm_target_rad', float('nan'))
        node.declare_parameter('validate_only', False)
        base = node.get_parameter('base_target_m').value
        arm = node.get_parameter('arm_target_rad').value

        validate_target('base_target_m', base, contract['base'])
        validate_target('arm_target_rad', arm, contract['arm'])
        node.get_logger().info(f'Цели приняты: база {base} м, рука {arm} рад')
        if node.get_parameter('validate_only').value:
            return 0
        return execute_mission(node, contract, {'base': base, 'arm': arm})
    except (OSError, ValueError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
