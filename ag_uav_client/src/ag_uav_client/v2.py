"""ROS-independent command validation and state data model for the air/ground V2 topics."""
import math

from .protocol import ProtocolError, point

COMMAND = '/air_ground/v2/command'
STATE = '/air_ground/v2/state'
UAV_STATE = '/air_ground/v2/uav_state'
INTENT = '/air_ground/v2/uav_intent'
QR_CAPTURE = '/air_ground/v2/qr_capture'  # Local to the UGV master.
MAX_JPEG_BYTES = 512 * 1024
OPERATIONS = {
    'SET_TARGET': {'target'},
    'REPORT_QR': {'qr'},
    'INSERT_MVP': {'mvp_id', 'point'},
    'DEL_MVP': {'mvp_id'},
    'UPDATE_MVP': {'mvp_id', 'point'},
    'PAUSE': set(),
    'RESUME': set(),
    'STOP': set(),
}
MAX_SEQ = (1 << 53) - 1


def _id(value, name):
    if not isinstance(value, str) or not value.strip() or len(value) > 128:
        raise ProtocolError(f'{name} must be a nonempty string of at most 128 characters')
    return value


def coordinates(value):
    if not isinstance(value, dict) or set(value) != {'lat', 'lon'}:
        raise ProtocolError('point must contain lat and lon')
    canonical = point(value['lat'], value['lon'])
    return {'lat': canonical['latitude'], 'lon': canonical['longitude']}


def number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def reported_point(value, metadata=frozenset()):
    if not isinstance(value, dict) or not set(value) <= {'lat', 'lon', 'image_id'} | metadata:
        raise ProtocolError('invalid reported point fields')
    result = coordinates({key: value[key] for key in ('lat', 'lon') if key in value})
    if 'image_id' in value:
        result['image_id'] = _id(value['image_id'], 'image_id')
    return result


def qr_report(value):
    required = {'qr_id', 'measured_at', 'revision'}
    if not isinstance(value, dict) or not required <= value.keys():
        raise ProtocolError('qr must contain qr_id, measured_at and revision')
    result = reported_point(value, required | {'altitude_m'})
    stamp, revision = value['measured_at'], value['revision']
    if not number(stamp) or stamp <= 0:
        raise ProtocolError('measured_at must be a positive timestamp')
    if type(revision) is not int or not 1 <= revision <= MAX_SEQ:
        raise ProtocolError('revision must be a positive V2 sequence-range integer')
    if 'altitude_m' in value:
        if not number(value['altitude_m']):
            raise ProtocolError('altitude_m must be finite')
        result['altitude_m'] = value['altitude_m']
    result.update(qr_id=_id(value['qr_id'], 'qr_id'), measured_at=stamp, revision=revision)
    return result


def validate(value, wire=True):
    op = value.get('op')
    if not isinstance(op, str) or op not in OPERATIONS:
        raise ProtocolError('unknown operation')
    base = {'op', 'task_id'}
    if wire:
        base |= {'version', 'seq', 'sent_at'}
        if type(value.get('version')) is not int or value['version'] != 2:
            raise ProtocolError('version must be 2')
        seq, stamp = value.get('seq'), value.get('sent_at')
        if type(seq) is not int or not 1 <= seq <= MAX_SEQ:
            raise ProtocolError('seq must be a positive V2 sequence-range integer')
        if not number(stamp) or stamp <= 0:
            raise ProtocolError('sent_at must be a positive timestamp')
    required = base | OPERATIONS[op]
    supported = required | ({'before_id'} if op == 'INSERT_MVP' else set())
    if op in ('SET_TARGET', 'REPORT_QR'):
        supported |= {'image'}
    if not required <= value.keys() <= supported:
        raise ProtocolError('missing or unexpected fields for ' + op)

    out = dict(value)
    for key in ('task_id', 'mvp_id', 'before_id'):
        if key in out:
            out[key] = _id(out[key], key)
    if 'target' in out:
        out['target'] = reported_point(out['target'])
    if 'point' in out:
        out['point'] = coordinates(out['point'])
    if 'qr' in out:
        out['qr'] = qr_report(out['qr'])
    if 'image' in out:
        image = out['image']
        if (image.format != 'jpeg' or not 4 <= len(image.data) <= MAX_JPEG_BYTES
                or bytes(image.data[:2]) != b'\xff\xd8' or bytes(image.data[-2:]) != b'\xff\xd9'
                or image.header.stamp.is_zero()):
            raise ProtocolError('image must be a stamped JPEG of at most 512 KiB')
    return out


def vehicle_position(lat=None, lon=None, stamp=None):
    return dict(lat=lat, lon=lon, measured_at=stamp, valid=lat is not None)


def snapshot(vehicle_id, now, position, *, task_id=None, phase=None, reason=None,
             active=None, mvps=None, target=None, last_command=None,
             qr_reports=None, last_qr_report=None):
    return dict(version=2, updated_at=now, vehicle_id=vehicle_id,
                vehicle_position=position, task_id=task_id, phase=phase, reason=reason,
                active_point=active, remaining_mvps=list(mvps or []), target=target,
                last_command=last_command, qr_reports=list(qr_reports or []),
                last_qr_report=last_qr_report)
