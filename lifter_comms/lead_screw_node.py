#!/usr/bin/env python3
"""Single-owner ROS bridge for lead-screw firmware 2.1.1."""
from concurrent.futures import Future, TimeoutError
import queue
import struct
import threading
from time import monotonic

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import serial

from lifter_interfaces.msg import Event, SupervisorState, Telemetry
from lifter_interfaces.srv import Command, SupervisedCommand, Supervision
from operator_lease import OperatorLease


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
        callbacks = ReentrantCallbackGroup()
        self.create_service(Command, 'lifter/command', self.submit_command, callback_group=callbacks)
        self.create_service(SupervisedCommand, 'lifter/supervised_command', self.submit_command, callback_group=callbacks)
        self.create_service(Supervision, 'lifter/supervision', self.submit_supervision, callback_group=callbacks)
        self.supervisor = self.create_publisher(
            SupervisorState, 'lifter/supervisor',
            QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.lease = OperatorLease()
        self.work = queue.Queue(maxsize=8)
        self.priority = queue.Queue(maxsize=8)
        self.shutdown = threading.Event()
        self.stop_phase = None
        self.stop_query = None
        self.drive_off = False
        self.firmware_state = None
        self.arm_available_since = float('inf')
        self.latched = False
        self.supervision_state = SupervisorState.DISARMED
        self.reason = 'startup'
        self.path = self.get_parameter('port').value
        self.boot_delay = self.get_parameter('boot_delay').value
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
        self.expired_snapshot = None
        self.deadline_watcher = threading.Thread(target=self.watch_deadline, daemon=True)
        self.deadline_watcher.start()
        self.worker = threading.Thread(target=self.run_transport, daemon=True)
        self.worker.start()

    def state(self, state, reason, drive_off=False):
        self.supervision_state, self.reason, self.drive_off = state, reason, drive_off
        self.supervisor.publish(SupervisorState(
            stamp=self.get_clock().now().to_msg(), state=state, reason=reason,
            drive_off_confirmed=drive_off))

    def submit(self, handler, request, response, priority=False):
        future = Future()
        try:
            (self.priority if priority else self.work).put_nowait((future, handler, request, response, monotonic()))
            return future.result(timeout=.2)
        except (queue.Full, TimeoutError):
            future.cancel()
            response = type(response)()
            response.message = 'Request queue unavailable or outcome unknown'
            return response

    def submit_command(self, request, response):
        if request.command not in (6, 8):
            session, deadline = self.lease.snapshot
            if (not session or getattr(request, 'session', '') != session or
                    self.expired_snapshot is self.lease.snapshot or monotonic() >= deadline):
                response.message = 'Valid operator lease required'
                return response
        return self.submit(self.command, request, response, request.command == 6)

    def submit_supervision(self, request, response):
        return self.submit(self.supervise, request, response, request.operation == Supervision.Request.RELEASE)

    def supervise(self, request, response):
        now = monotonic()
        if request.operation == Supervision.Request.ARM:
            if (self.lease.session or not self.ready or self.stop_phase or
                    not self.drive_off or self.firmware_state != 0):
                response.message = 'Arm requires an available, confirmed drive-off Idle bridge'
                return response
            self.lease.arm(now)
            self.latched = False
            self.state(SupervisorState.ARMED, 'operator armed', True)
        elif request.operation == Supervision.Request.RENEW:
            if not self.lease.renew(request.session, request.challenge, now):
                response.message = 'Invalid, stale or expired renewal'
                return response
        elif request.operation == Supervision.Request.RELEASE:
            if not self.lease.active(now) or request.session != self.lease.session:
                response.message = 'No matching operator lease'
                return response
            self.begin_stop('operator released')
            response.accepted = True
            return response
        else:
            response.message = 'Unsupported supervision operation'
            return response
        response.accepted = True
        response.session, response.challenge = self.lease.session, self.lease.challenge
        return response

    def cancel_operations(self):
        sequences = {self.active[1]} if self.active else set()
        if self.candidate is not None:
            sequences.add(self.candidate)
        if self.pending and self.pending[0] != 16:
            sequences.add(self.pending[1])
        self.pending = self.active = self.candidate = None
        for sequence in sequences:
            self.publish_event(0xe1, sequence)

    def begin_stop(self, reason, expired=False):
        self.lease.revoke()
        self.arm_available_since = float('inf')
        self.latched |= expired
        if self.stop_phase:
            return self.stop_sequence
        if expired:
            self.state(SupervisorState.LEASE_EXPIRED, reason)
        sequence = self.next_sequence()
        self.cancel_operations()
        self.stop_sequence = sequence
        self.stop_phase = 'stop'
        self.stop_deadline = monotonic() + .45
        self.state(SupervisorState.STOP_PENDING, reason)
        return sequence

    def watch_deadline(self):
        # The serial worker owns mutations. This observer only latches an immutable
        # generation, so a concurrent rearm cannot inherit an earlier expiry.
        while not self.shutdown.is_set():
            snapshot = self.lease.snapshot
            if snapshot[0] and monotonic() >= snapshot[1]:
                self.expired_snapshot = snapshot
            self.shutdown.wait(.01)

    def check_lease(self):
        if self.lease.session and (self.expired_snapshot is self.lease.snapshot or
                                   not self.lease.active(monotonic())):
            self.begin_stop('operator lease expired', expired=True)

    def run_transport(self):
        self.state(SupervisorState.DISARMED, 'waiting for firmware handshake')
        try:
            while not self.shutdown.is_set():
                self.check_lease()
                try:
                    for pending_work in (self.priority, self.work):
                        self.check_lease()
                        try:
                            future, handler, request, response, received = pending_work.get_nowait()
                        except queue.Empty:
                            continue
                        if future.set_running_or_notify_cancel():
                            try:
                                if (handler == self.supervise and
                                        request.operation == Supervision.Request.ARM and
                                        received < self.arm_available_since):
                                    response.message = 'Arm requires a fresh request after drive-off verification'
                                    future.set_result(response)
                                else:
                                    future.set_result(handler(request, response))
                            except (OSError, serial.SerialException) as error:
                                future.set_result(response)
                                raise error
                    self.poll(monotonic())
                except (OSError, serial.SerialException) as error:
                    self.disconnect(str(error))
                self.shutdown.wait(.01)
        finally:
            if self.port:
                try:
                    self.send(6, self.next_sequence())
                except (OSError, serial.SerialException):
                    pass
                self.port.close()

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
        self.lease.revoke()
        self.arm_available_since = float('inf')
        self.cancel_operations()
        if self.port:
            try:
                self.send(6, self.next_sequence())
            except (OSError, serial.SerialException):
                pass
            self.port.close()
        self.port = None
        self.ready = False
        self.stop_phase = None
        self.firmware_state = None
        self.latched = True
        self.connect_after = monotonic() + 1.6
        self.state(SupervisorState.FAULTED, reason)
        self.publish_event(0xe0)

    def command(self, request, response):
        code = request.command
        response.message = 'Bridge unavailable or command unsupported'
        if code == 6 and self.port and (self.ready or self.stop_phase):
            response.sequence = self.begin_stop('operator STOP')
            response.queued = True
            response.message = 'STOP queued; await drive-off evidence'
            return response
        if not self.ready or self.stop_phase or code not in (1, 2, 3, 4, 5, 8, 9, 17):
            return response
        now = monotonic()
        if code != 8 and (not self.lease.active(now) or
                          self.lease.deadline - now <= .07 or
                          getattr(request, 'session', '') != self.lease.session):
            response.message = 'Valid operator lease required'
            return response
        if code == 8 and (not self.drive_off or self.firmware_state != 5):
            response.message = 'CLEAR requires confirmed drive-off Fault state'
            return response
        if self.pending or now < self.next_send:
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
        if code <= 4:
            self.state(SupervisorState.ARMED, 'motion requested')
            self.active = code, sequence, now + (17 if code == 1 else 9)
        if code != 8 and self.lease.deadline - monotonic() <= .07:
            if code <= 4:
                self.active = None
            response.message = 'Valid operator lease required'
            return response
        self.request(code, sequence, request.value if code in (2, 3, 9) else 0)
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
            self.firmware_state = sample.state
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
            self.publish_event(*frame)
            self.firmware_state = 5
            self.latched = True
            if self.ready:
                self.begin_stop('firmware fault')
            return
        if self.stop_phase:
            self.stop_frame(code, sequence, value, flags)
            return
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
                self.phase = 'off'
        elif self.phase == 'off':
            if value or flags:
                self.disconnect('Motor drive not off after handshake')
                return
            self.drive_off = True
            self.phase = 'telemetry'
        elif self.phase == 'telemetry':
            self.ready = True
            self.arm_available_since = self.last_sample = monotonic()
            self.state(SupervisorState.FAULTED if self.latched else SupervisorState.DISARMED,
                       'explicit operator arm required', True)

    def stop_frame(self, code, sequence, value, flags):
        if sequence != self.stop_query:
            return
        if self.stop_phase == 'ack' and code == 0x80:
            self.publish_event(code, sequence, value, flags)
            self.stop_phase = 'status'
        elif self.stop_phase == 'status_reply' and code == 0x82 and flags in (0, 5):
            self.firmware_state = flags
            self.stop_phase = 'pwm'
        elif self.stop_phase == 'pwm_reply' and code == 0x8a and value == 0 and flags == 0:
            self.stop_phase = None
            self.publish_event(0xe2, self.stop_sequence, flags=self.firmware_state)
            self.state(SupervisorState.FAULTED if self.latched else SupervisorState.DISARMED,
                       self.reason + '; firmware reports drive off', True)
            # Recover the last accepted move sequence after preemption.
            self.ready = False
            self.phase = 'sequence'
        elif self.stop_phase == 'status_reply' and code == 0x82:
            self.stop_phase = 'status'

    def poll_stop(self, now):
        if now >= self.stop_deadline:
            self.disconnect('STOP could not be confirmed; UART lease renewal disabled')
        elif self.stop_phase == 'stop':
            self.stop_query = self.stop_sequence
            self.send(6, self.stop_query)
            self.stop_phase = 'ack'
            self.stop_ack_deadline = now + .12
        elif self.stop_phase == 'ack' and now >= self.stop_ack_deadline:
            self.stop_phase = 'status'
        elif self.stop_phase in ('status', 'pwm') and now >= self.next_send:
            self.stop_query = self.next_sequence()
            if self.stop_phase == 'status':
                self.send(7, self.stop_query)
                self.stop_phase = 'status_reply'
            else:
                self.send(18, self.stop_query, 6)
                self.stop_phase = 'pwm_reply'

    def poll(self, now):
        if not self.port:
            path = self.path
            if not path or now < self.connect_after:
                return
            self.port = serial.Serial(path, 115200, timeout=0, write_timeout=.05, exclusive=True)
            self.next_send = now + self.boot_delay
            self.phase = 'version'
            self.buffer = bytearray()
            self.sample = []
        if self.stop_phase == 'stop':
            self.poll_stop(now)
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
        self.check_lease()
        if self.stop_phase:
            self.poll_stop(monotonic())
            return
        if (self.pending and now >= self.pending[2] or self.active and now >= self.active[2]
                or self.ready and now - self.last_sample >= 1.25):
            self.disconnect('Firmware response, completion or telemetry timed out')
            return
        if self.pending or now < self.next_send:
            return
        if not self.ready:
            code, value = {'version': (18, 0), 'status': (7, 0), 'stop': (6, 0),
                           'sequence': (18, 18), 'scale': (18, 21), 'off': (18, 6),
                           'telemetry': (10, 0)}[self.phase]
            self.request(code, self.next_sequence(), value)
        elif (now >= self.next_ping and self.lease.active(monotonic()) and
              self.lease.deadline - monotonic() > .07):
            self.next_ping = now + .30
            self.request(16, self.next_sequence())


def main():
    rclpy.init()
    node = Bridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown.set()
        node.deadline_watcher.join(timeout=.1)
        node.worker.join(timeout=1.)
        executor.shutdown(timeout_sec=1.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
