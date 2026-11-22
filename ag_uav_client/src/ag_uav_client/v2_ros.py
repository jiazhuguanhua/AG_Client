"""Convert between generated V2 ROS messages and the route/executor data model."""
from slicer_air_ground_msgs.msg import (
    V2Command, V2Point, V2Position, V2QrReport, V2Receipt, V2RoutePoint, V2State,
)

from .v2 import OPERATIONS, validate


def _point(message):
    value = dict(lat=message.lat, lon=message.lon)
    if message.image_id:
        value['image_id'] = message.image_id
    return value


def _qr(message):
    value = dict(_point(message), qr_id=message.qr_id,
                 measured_at=message.measured_at, revision=message.revision)
    if message.has_altitude:
        value['altitude_m'] = message.altitude_m
    if message.task_id:
        value['task_id'] = message.task_id
    return value


def _qr_message(value):
    fields = dict(value)
    if 'altitude_m' in fields:
        fields['has_altitude'] = True
    return V2QrReport(**fields)


def command_from_ros(message, *, wire=True):
    value = dict(op=message.op, task_id=message.task_id)
    if wire:
        value.update(version=message.version, seq=message.seq, sent_at=message.sent_at)
    for key in OPERATIONS.get(message.op, ()):
        field = getattr(message, key)
        if key == 'qr':
            value[key] = _qr(field)
        elif key in ('point', 'target'):
            if getattr(message, 'has_' + key):
                value[key] = _point(field)
        else:
            value[key] = field
    if message.before_id:
        value['before_id'] = message.before_id
    if message.image.data:
        value['image'] = message.image
    return value


def command_to_ros(value, *, wire=True):
    fields = validate(value, wire=wire)
    for key in ('point', 'target'):
        if key in fields:
            fields[key] = V2Point(**fields[key])
            fields['has_' + key] = True
    if 'qr' in fields:
        fields['qr'] = _qr_message(fields['qr'])
    return V2Command(**fields)


def _receipt_message(value):
    if value is None:
        return V2Receipt()
    fields = {key: item for key, item in value.items() if item is not None}
    fields['processed'] = value['accepted'] is not None
    return V2Receipt(**fields)


def _receipt(message, *, qr=False):
    if not message.seq:
        return None
    value = dict(task_id=message.task_id or None, seq=message.seq, op=message.op or None,
                 sent_at=message.sent_at or None, received_at=message.received_at or None,
                 accepted=message.accepted if message.processed else None,
                 reason=message.reason or None)
    if qr:
        value['qr_id'] = message.qr_id or None
    return value


def state_to_ros(value):
    fields = dict(value)
    for key in ('task_id', 'phase', 'reason'):
        fields[key] = fields[key] or ''
    fields['vehicle_position'] = V2Position(**{
        key: item for key, item in fields['vehicle_position'].items() if item is not None
    })
    if fields['active_point']:
        active = dict(fields['active_point'])
        active['mvp_id'] = active['mvp_id'] or ''
        fields['active_point'] = V2RoutePoint(**active)
    else:
        fields['active_point'] = V2RoutePoint()
    fields['remaining_mvps'] = [V2RoutePoint(**item) for item in fields['remaining_mvps']]
    target = fields['target']
    fields['has_target'] = target is not None
    fields['target'] = V2Point(**(target or {}))
    fields['qr_reports'] = [_qr_message(item) for item in fields['qr_reports']]
    for key in ('last_command', 'last_qr_report'):
        fields[key] = _receipt_message(fields[key])
    return V2State(**fields)


def state_from_ros(message):
    position, active = message.vehicle_position, message.active_point
    return dict(
        version=message.version, vehicle_id=message.vehicle_id, updated_at=message.updated_at,
        task_id=message.task_id or None, phase=message.phase or None, reason=message.reason or None,
        vehicle_position=dict(valid=position.valid, lat=position.lat if position.valid else None,
                              lon=position.lon if position.valid else None,
                              measured_at=position.measured_at if position.valid else None),
        active_point=dict(kind=active.kind, mvp_id=active.mvp_id or None,
                          lat=active.lat, lon=active.lon) if active.kind else None,
        remaining_mvps=[dict(mvp_id=p.mvp_id, lat=p.lat, lon=p.lon) for p in message.remaining_mvps],
        target=_point(message.target) if message.has_target else None,
        last_command=_receipt(message.last_command),
        qr_reports=[_qr(report) for report in message.qr_reports],
        last_qr_report=_receipt(message.last_qr_report, qr=True),
    )
