"""Pi-only motor transport. Do not retry writes after an ambiguous response."""
import json
from pathlib import Path
import socket
import threading
import time

ADDRESS = Path.home() / 'botdrive' / '.onboard' / 'motor.sock'

class MotorLink(threading.local):
    def __init__(self, address=ADDRESS):
        self.address = str(address)
        self.connection = None
        self.timing = {}

    def close(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None

    def call(self, path, data=None):
        if path not in ('/status','/cmd'):
            raise ValueError('Invalid local motor operation')
        self.timing = {}
        start = time.monotonic_ns()
        end = start + 300_000_000
        try:
            payload = json.dumps(dict(path=path, data=data, expires_ns=end),
                                 allow_nan=False, separators=(',', ':')).encode() + b'\n'
            if self.connection is None:
                self.connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                self.connection.settimeout(.3)
                self.connection.connect(self.address)
            self.connection.settimeout(.3)
            sent = time.monotonic_ns()
            self.connection.sendall(payload)
            packet = bytearray()
            while not packet.endswith(b'\n'):
                left = end - time.monotonic_ns()
                if left <= 0:
                    raise TimeoutError('Motor response overdue')
                self.connection.settimeout(left / 1e9)
                part = self.connection.recv(8192)
                if not part or len(packet)+len(part) > 32768:
                    raise OSError('Invalid motor response')
                packet.extend(part)
            replied = time.monotonic_ns()
            response = json.loads(packet)
            code, body = response['code'], response['body']
            if type(code) is not int or not isinstance(body,dict):
                raise ValueError('Invalid motor reply')
            if code == 200 and path == '/cmd':
                decoded = time.monotonic_ns()
                self.timing = dict(motorRoundTripMs=round((decoded-start)/1e6,3),
                                   motorSendUs=sent//1000, motorReplyUs=replied//1000,
                                   motorDecodedUs=decoded//1000)
                if type(body.get('motor_ready_ns')) is int:
                    self.timing['motorReadyUs'] = body['motor_ready_ns']//1000
                for field, alias in (('drive_ticks','driveTicks'),('drive_skipped_slots','driveSkippedSlots'),
                                     ('cmd_seq','cmdSeq'),('cmd_accepted_ns','acceptedMonoMs'),
                                     ('motor_received_ns','motorReceivedMs'),('motor_lock_ns','motorLockMs'),
                                     ('output_cmd_seq','outputCmdSeq'),('output_tick_ns','outputTickMs'),
                                     ('output_write_ns','outputWriteMs')):
                    value = body.get(field)
                    if type(value) is int:
                        self.timing[alias] = round(value/1e6,3) if field.endswith('_ns') else value
            return code, body
        except (OSError, TypeError, ValueError, KeyError) as exc:
            self.close()
            raise OSError('Motor connection lost') from exc
