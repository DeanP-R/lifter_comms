#!/usr/bin/env python3
"""Single-owner ROS bridge for lead-screw firmware 2.1.1."""
import struct
from time import monotonic

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
import serial

from lifter_interfaces.msg import Event, Telemetry
from lifter_interfaces.srv import Command


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


class Bridge(Node):
    def __init__(self):
        super().__init__('lead_screw_lifter')
        self.declare_parameter('port', '')
        self.declare_parameter('boot_delay', 2.0)
        self.events = self.create_publisher(Event, 'lifter/events', 50)
        self.samples = self.create_publisher(Telemetry, 'lifter/telemetry', 20)
        self.create_service(Command, 'lifter/command', self.command)
        self.connect_after = 0
        self.port = None
        self.sequence = 127
        self.ready = False
        self.pending = None
        self.active = None
        self.last_motion = 0
        self.sample = []
        self.candidate = None
        self.last_sample = None
        self.next_ping = 0
        self.phase = 'version'
        self.resync_after_stop = False
        self.create_timer(.01, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def send(self, code, sequence, value=0):
        body = struct.pack('<BBiB', code, sequence, value, 0)
        self.port.write(b'\xaa' + body + bytes((crc8(body), 0x55)))
        self.next_send = monotonic() + .03

    def next_sequence(self):
        while True:
            self.sequence = (self.sequence + 1) & 255
            if self.sequence not in (self.candidate,
                                     self.pending[1] if self.pending else None,
                                     self.active[1] if self.active else None):
                return self.sequence

    def request(self, code, sequence, value=0):
        self.send(code, sequence, value)
        self.pending = code, sequence, monotonic() + .8

    def publish_event(self, code, sequence=0, value=0, flags=0):
        event = Event(code=code, sequence=sequence, value=value, flags=flags)
        event.stamp = self.get_clock().now().to_msg()
        self.events.publish(event)

    def disconnect(self, reason):
        self.get_logger().warning(reason)
        if self.port:
            try:
                self.send(6, self.next_sequence())
            except (OSError, serial.SerialException):
                pass
            self.port.close()
        self.port = None
        self.pending = self.active = self.candidate = None
        self.ready = False
        self.resync_after_stop = False
        self.connect_after = monotonic() + 1
        self.publish_event(0xe0)

    def command(self, request, response):
        code = request.command
        response.message = 'Bridge unavailable or command unsupported'
        if not self.ready or code not in (1, 2, 3, 4, 5, 6, 8, 9, 17):
            return response
        if code != 6 and (self.pending or monotonic() < self.next_send):
            response.message = 'Request in progress'
            return response
        if code == 17 and request.candidate_sequence != self.candidate:
            response.message = 'No matching home candidate'
            return response
        if code in (1, 2, 3, 4) and (self.active or self.candidate is not None):
            response.message = 'Operation in progress'
            return response
        sequence = ((self.last_motion + 1) & 255 if code <= 4
                    else request.candidate_sequence if code == 17 else self.next_sequence())
        try:
            self.request(code, sequence, request.value if code in (2, 3, 9) else 0)
        except (OSError, serial.SerialException) as error:
            self.disconnect(str(error))
            return response
        if code <= 4:
            self.active = code, sequence, monotonic() + (17 if code == 1 else 9)
        elif code == 6:
            self.active = self.candidate = None
            self.resync_after_stop = True
        response.queued = True
        response.sequence = sequence
        response.message = 'Sent; await firmware event'
        return response

    def telemetry(self, frame):
        code, sequence, _, _ = frame
        if code == 0x86:
            self.sample = [frame]
            self.sample_at = monotonic()
        elif (self.sample and self.sample[0][1] == sequence and
              code == 0x86 + len(self.sample) and monotonic() - self.sample_at < .25):
            self.sample.append(frame)
            if len(self.sample) != 3:
                return
            (_, _, distance, flags), (_, _, encoder, _), (_, _, raw, diag) = self.sample
            sample = Telemetry(sequence=sequence, state=flags & 15, homed=bool(flags & 16),
                               distance_valid=bool(flags & 128), distance_fresh=bool(flags & 32),
                               distance_mm=distance, encoder_counts=encoder,
                               encoder_mm=encoder / self.scale,
                               sensor_diagnostic=raw & 0xffffffff, sensor_flags=diag)
            sample.stamp = self.get_clock().now().to_msg()
            self.samples.publish(sample)
            self.sample = []
            self.last_sample = monotonic()
        else:
            self.sample = []

    def frame(self, frame):
        code, sequence, value, flags = frame
        if 0x86 <= code <= 0x88:
            if self.ready:
                self.telemetry(frame)
            return
        if code == 0x85:
            self.active = self.candidate = None
            self.publish_event(*frame)
        if self.active and self.active[1] == sequence:
            operation = self.active[0]
            if code == 0x89 and operation == 1:
                self.last_motion = sequence
                self.active = None
                self.candidate = sequence
            elif code == 0x84 and operation in (2, 3):
                self.last_motion = sequence
                self.active = None
        if code == 0x83 and sequence == self.candidate:
            self.candidate = None
        if code in (0x83, 0x84, 0x89):
            self.publish_event(*frame)
        if not self.pending or self.pending[1] != sequence:
            return
        command = self.pending[0]
        expected = {7: 0x82, 18: 0x8a}.get(command, 0x80)
        if code not in (expected, 0x81):
            return
        self.pending = None
        if self.ready:
            if command == 16:
                return
            self.publish_event(*frame)
            if command == 5 and code == 0x80:
                self.active = None
            if command == 6 and self.resync_after_stop:
                self.resync_after_stop = False
                self.ready = False
                self.phase = 'sequence'
            if command <= 4:
                if code == 0x81:
                    self.active = None
                else:
                    self.last_motion = sequence
                    if command == 4 and self.active:
                        self.active = command, sequence, float('inf')
            return
        if code == 0x81:
            self.disconnect('Firmware handshake rejected')
        elif self.phase == 'version':
            if value != 0x020101:
                self.disconnect(f'Unsupported firmware version {value:#x}')
            else:
                self.phase = 'status'
        elif self.phase == 'status':
            self.phase = 'stop' if flags in (1, 2, 3, 6) else 'sequence'
        elif self.phase == 'stop':
            self.phase = 'sequence'
        elif self.phase == 'sequence':
            self.last_motion = value if flags else 0
            self.phase = 'scale'
        elif self.phase == 'scale':
            if value <= 0:
                self.disconnect('Invalid firmware encoder calibration')
            else:
                self.scale = value
                self.phase = 'telemetry'
        elif self.phase == 'telemetry':
            self.ready = True
            self.last_sample = monotonic()

    def tick(self):
        now = monotonic()
        try:
            self.poll(now)
        except (OSError, serial.SerialException) as error:
            self.disconnect(str(error))

    def poll(self, now):
        if not self.port:
            path = self.get_parameter('port').value
            if not path or now < self.connect_after:
                return
            self.port = serial.Serial(path, 115200, timeout=0, write_timeout=.05, exclusive=True)
            self.next_send = now + self.get_parameter('boot_delay').value
            self.phase = 'version'
            self.buffer = bytearray()
        self.buffer.extend(self.port.read(256))
        while self.port and self.buffer:
            if self.buffer[0] != 0xaa:
                del self.buffer[0]
            elif len(self.buffer) < 10:
                break
            elif self.buffer[9] == 0x55 and crc8(self.buffer[1:8]) == self.buffer[8]:
                frame = struct.unpack('<BBiB', self.buffer[1:8])
                del self.buffer[:10]
                self.frame(frame)
            else:
                del self.buffer[0]
        if not self.port:
            return
        if (self.pending and now >= self.pending[2] or self.active and now >= self.active[2]
                or self.ready and now - self.last_sample >= 1.25):
            self.disconnect('Firmware response, completion or telemetry timed out')
            return
        if self.pending or now < self.next_send:
            return
        if not self.ready:
            code, value = {'version': (18, 0), 'status': (7, 0), 'stop': (6, 0),
                           'sequence': (18, 18), 'scale': (18, 21), 'telemetry': (10, 0)}[self.phase]
            self.request(code, self.next_sequence(), value)
        elif now >= self.next_ping:
            self.next_ping = now + .30
            self.request(16, self.next_sequence())


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.port:
            try:
                node.send(6, node.next_sequence())
            except (OSError, serial.SerialException):
                pass
            node.port.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
