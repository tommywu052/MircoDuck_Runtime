"""Board-side stdlib transport and canonical raw sensor adapter."""
import http.client
import json
import math
import time


class PolicyClient:
    def __init__(self, host='127.0.0.1', port=8098, timeout=.2, setup_timeout=2.):
        self.host, self.port, self.timeout = host, port, timeout
        self.setup_timeout = setup_timeout
        self.connection = None

    def call(self, **message):
        # Session setup/status contain no motor command. SSH channel creation
        # must not consume the 200 ms budget reserved for live policy steps.
        budget = self.setup_timeout if message.get('op') in ('start', 'status', 'stop') else self.timeout
        if self.connection is None:
            self.connection = http.client.HTTPConnection(self.host, self.port, timeout=budget)
        self.connection.timeout = budget
        if self.connection.sock is not None:
            self.connection.sock.settimeout(budget)
        begun = time.monotonic()
        try:
            self.connection.request('POST', '/', json.dumps(message, allow_nan=False),
                                    {'Content-Type': 'application/json'})
            response = self.connection.getresponse()
            payload = response.read(65536)
            result = json.loads(payload)
            if response.status != 200:
                raise RuntimeError(result.get('error', 'Inference request rejected'))
            if time.monotonic()-begun > budget:
                raise TimeoutError('Policy '+str(message.get('op'))+' response arrived too late')
            return result
        except Exception:
            self.close()
            raise

    def close(self):
        if self.connection:
            self.connection.close()
        self.connection = None


def finite(values, count, name):
    if not isinstance(values, (tuple, list)) or len(values) != count or not all(
            type(v) in (int, float) and math.isfinite(v) for v in values):
        raise ValueError('Missing measured '+name)
    return list(values)


def sensor_packet(raw, received, frame):
    """No finite-difference or zero-filled substitutes for gyro/joint velocity."""
    stamp = float(received)
    if 'sensor_read_ns' in raw:
        read_ns = raw['sensor_read_ns']
        if type(read_ns) is not int or read_ns <= 0:
            raise ValueError('Invalid measured sensor read timestamp')
        stamp = read_ns / 1e9
        if stamp > float(received) + .001:
            raise ValueError('Measured sensor timestamp is ahead of receipt clock')
    state = dict(q=finite(raw.get('joints'), 15, 'joints'),
                 dq=finite(raw.get('velocities'), 15, 'velocities'),
                 gyro=finite(raw.get('imu', {}).get('gyro'), 3, 'trunk gyro'),
                 grav=finite(raw.get('safety', {}).get('gravity'), 3, 'gravity'),
                 stamp=stamp)
    if not frame or not frame.get('t_ns'):
        raise ValueError('Missing timestamped raw ToF frame')
    tof = dict(mm=finite(frame.get('distance_mm'), 64, 'ToF ranges'),
               status=finite(frame.get('status'), 64, 'ToF statuses'), stamp=frame['t_ns']/1e9)
    if 'nb_target_detected' in frame:
        tof['count'] = finite(frame['nb_target_detected'], 64, 'ToF target count')
    return state, tof


def checked_command(command):
    vx, vy, wz = finite(command, 3, 'RL command')
    if not (0 <= vx <= .150001 and abs(vy) <= .050001 and abs(wz) <= .750001
            and abs(vy) <= .35*vx+1e-6):
        raise ValueError('RL command outside upstream deployment envelope')
    return [vx, vy, wz]
