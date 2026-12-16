"""Pure decision logic; does not import networking or ROS."""
import base64
import ipaddress
import math
import struct
import time

PACKET = struct.pack('<iii', 0x21010202, 0, 0)
class Gate:
    def __init__(self, robot_ip, port, dry_run=True, send=None, timeout=2.0):
        self.robot_ip = str(ipaddress.IPv4Address(robot_ip))
        self.port = int(port)
        if not 1 <= self.port <= 65535 or not 0.1 <= timeout <= 5:
            raise ValueError('port or timeout out of range')
        self.dry_run = bool(dry_run)
        self.send = send
        self.timeout = timeout
        self.observation = None
        self.used = False
    def observe(self, msg, mono, wall):
        self.observation = None
        try:
            if msg['source_ip'] != self.robot_ip or type(msg['basic_state_reference_only']) is not int:
                return False
            raw = base64.b64decode(msg['packet_base64'], validate=True)
            if len(raw) != 220 or struct.unpack_from('<III', raw, 0) != (0x0901,208,1):
                return False
            state = struct.unpack_from('<i', raw, 12)[0]
            if state != msg['basic_state_reference_only'] or msg['packet_bytes'] != 220:
                return False
            stamp = float(msg['received_unix_time'])
            age = wall - stamp
            if not math.isfinite(stamp) or not -0.25 <= age <= self.timeout:
                return False
            self.observation = (state, mono, stamp)
            return True
        except (KeyError, TypeError, ValueError, struct.error):
            return False
    def request(self, goal, mono, wall):
        if goal not in ('stand', 'lie'): return False, 'unknown goal'
        if self.used: return False, 'already attempted: restart and reassess before another request'
        if self.observation is None: return False, 'no valid status observation'
        state, observed, stamp = self.observation
        age_mono = mono - observed
        age_wall = wall - stamp
        if not 0 <= age_mono <= self.timeout or not -0.25 <= age_wall <= self.timeout:
            return False, 'status observation expired'
        allowed_states = (1, 98) if goal == 'stand' else (6,)
        if state not in allowed_states: return False, 'status incompatible with requested goal'
        # Latch before any send, including errors, to prevent accidental retry.
        self.used = True
        if self.dry_run: return True, 'DRY RUN: no UDP sent; one attempt consumed'
        if self.send is None: return False, 'send unavailable; attempt consumed'
        try:
            n = self.send(PACKET, (self.robot_ip, self.port))
        except OSError as exc:
            return False, 'send failed; do not retry automatically: ' + str(exc)
        if n != len(PACKET): return False, 'short UDP send; result unknown; no retry'
        return True, 'UDP handed to local network; movement not confirmed'
