#!/usr/bin/env python3


# import threading
# import time

# import rclpy
# from rclpy.node import Node

# from std_srvs.srv import Trigger
# from lifter_comms.srv import SetAngle

# import serial


# START = 0xAA
# END = 0x55

# CMD_SET_ANGLE = 0x01
# CMD_SET_MODE = 0x02
# CMD_STOP = 0x03
# CMD_HEARTBEAT = 0x10
# CMD_GET_STATUS = 0x20

# CMD_ACK = 0xF0
# CMD_STATUS = 0xF1

# MODE_SCAN = 0x00
# MODE_CALIBRATE = 0x01


# class ProbeLifterSerialNode(Node):
#     def __init__(self):
#         super().__init__("probe_lifter_serial_node")

#         self.declare_parameter("port", "/dev/ttyUSB0")
#         self.declare_parameter("baud", 115200)
#         self.declare_parameter("serial_timeout", 0.25)

#         self.port = self.get_parameter("port").value
#         self.baud = int(self.get_parameter("baud").value)
#         self.serial_timeout = float(self.get_parameter("serial_timeout").value)

#         self.lock = threading.Lock()
#         self.ser = None

#         self.connect_serial()

#         self.create_service(SetAngle, "probe_lifter/set_angle", self.set_angle_cb)        
#         self.create_service(Trigger, "probe_lifter/scan", self.scan_cb)
#         self.create_service(Trigger, "probe_lifter/calibrate", self.calibrate_cb)
#         self.create_service(Trigger, "probe_lifter/stop", self.stop_cb)
#         self.create_service(Trigger, "probe_lifter/heartbeat", self.heartbeat_cb)
#         self.create_service(Trigger, "probe_lifter/get_status", self.get_status_cb)

#         self.get_logger().info("Probe lifter serial node ready")

#     def connect_serial(self):
#         try:
#             self.ser = serial.Serial(
#                 self.port,
#                 self.baud,
#                 timeout=self.serial_timeout,
#                 write_timeout=self.serial_timeout,
#             )

#             time.sleep(2.0)  # Nano may reset when serial opens
#             self.ser.reset_input_buffer()
#             self.ser.reset_output_buffer()

#             self.get_logger().info(f"Connected to Nano on {self.port} at {self.baud}")

#         except serial.SerialException as e:
#             self.get_logger().error(f"Could not open serial port {self.port}: {e}")
#             self.ser = None

#     def make_packet(self, cmd: int, value: int) -> bytes:
#         checksum = cmd ^ value
#         return bytes([START, cmd, value, checksum, END])

#     def read_packet(self):
#         """
#         Reads one valid 5-byte framed packet.
#         Returns:
#             (cmd, value) if valid
#             None if timeout or invalid
#         """
#         start_time = time.time()

#         while time.time() - start_time < self.serial_timeout:
#             b = self.ser.read(1)

#             if not b:
#                 return None

#             if b[0] != START:
#                 continue

#             rest = self.ser.read(4)

#             if len(rest) != 4:
#                 return None

#             cmd, value, checksum, end = rest

#             if end != END:
#                 return None

#             if (cmd ^ value) != checksum:
#                 return None

#             return cmd, value

#         return None

#     def send_command(self, cmd: int, value: int, expect_status: bool = False):
#         """
#         Sends command to Nano and waits for ACK.
#         Optionally also captures status response.
#         """
#         if self.ser is None or not self.ser.is_open:
#             self.connect_serial()

#         if self.ser is None:
#             return False, "Serial port not available", None

#         packet = self.make_packet(cmd, value)

#         with self.lock:
#             try:
#                 self.ser.reset_input_buffer()
#                 self.ser.write(packet)
#                 self.ser.flush()

#                 ack_ok = False
#                 status_value = None
#                 messages = []

#                 deadline = time.time() + 1.0

#                 while time.time() < deadline:
#                     response = self.read_packet()

#                     if response is None:
#                         continue

#                     rx_cmd, rx_value = response

#                     if rx_cmd == CMD_ACK:
#                         if rx_value == 0:
#                             messages.append("ACK fail")
#                             return False, "; ".join(messages), status_value

#                         ack_ok = True
#                         messages.append(f"ACK ok for command 0x{rx_value:02X}")

#                     elif rx_cmd == CMD_STATUS or rx_cmd == CMD_GET_STATUS:
#                         status_value = rx_value
#                         messages.append(f"status angle={rx_value}")

#                     else:
#                         messages.append(f"unexpected response cmd=0x{rx_cmd:02X}, value={rx_value}")

#                     if ack_ok and not expect_status:
#                         return True, "; ".join(messages), status_value

#                     if ack_ok and expect_status and status_value is not None:
#                         return True, "; ".join(messages), status_value

#                 if ack_ok:
#                     return True, "; ".join(messages), status_value

#                 return False, "No ACK received", status_value

#             except serial.SerialException as e:
#                 self.get_logger().error(f"Serial error: {e}")
#                 try:
#                     self.ser.close()
#                 except Exception:
#                     pass
#                 self.ser = None
#                 return False, f"Serial error: {e}", None

#     def set_angle_cb(self, request, response):
#         angle = int(request.angle)

#         if angle < 0 or angle > 180:
#             response.success = False
#             response.message = "Angle must be 0-180 degrees"
#             return response

#         ok, msg, _ = self.send_command(CMD_SET_ANGLE, angle)

#         response.success = ok
#         response.message = msg
#         return response

#     def scan_cb(self, request, response):
#         ok, msg, _ = self.send_command(CMD_SET_MODE, MODE_SCAN)

#         response.success = ok
#         response.message = msg
#         return response

#     def calibrate_cb(self, request, response):
#         ok, msg, _ = self.send_command(CMD_SET_MODE, MODE_CALIBRATE)

#         response.success = ok
#         response.message = msg
#         return response

#     def stop_cb(self, request, response):
#         ok, msg, _ = self.send_command(CMD_STOP, 0)

#         response.success = ok
#         response.message = msg
#         return response

#     def heartbeat_cb(self, request, response):
#         ok, msg, _ = self.send_command(CMD_HEARTBEAT, 0)

#         response.success = ok
#         response.message = msg
#         return response

#     def get_status_cb(self, request, response):
#         ok, msg, angle = self.send_command(CMD_GET_STATUS, 0, expect_status=True)

#         response.success = ok

#         if angle is not None:
#             response.message = f"Current angle: {angle} deg | {msg}"
#         else:
#             response.message = msg

#         return response


# def main(args=None):
#     rclpy.init(args=args)

#     node = ProbeLifterSerialNode()

#     try:
#         rclpy.spin(node)
#     finally:
#         if node.ser is not None and node.ser.is_open:
#             node.ser.close()

#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == "__main__":
#     main()


#!/usr/bin/env python3

import threading
import time

import rclpy
from rclpy.node import Node

from std_srvs.srv import Trigger
from lifter_comms.srv import SetAngle

import serial


# ============================================================
# Protocol constants
# ============================================================

START_BYTE = 0xAA
END_BYTE = 0x55
PACKET_SIZE = 10

CMD_HOME = 0x01
CMD_MOVE_ABSOLUTE = 0x02
CMD_MOVE_RELATIVE = 0x03
CMD_START_TRACKING = 0x04
CMD_STOP_TRACKING = 0x05
CMD_STOP = 0x06
CMD_GET_STATUS = 0x07
CMD_CLEAR_FAULT = 0x08
CMD_SET_STANDOFF = 0x09
CMD_PING = 0x10

RESPONSE_ACK = 0x80
RESPONSE_NACK = 0x81
RESPONSE_STATUS = 0x82
RESPONSE_HOME_COMPLETE = 0x83
RESPONSE_MOVE_COMPLETE = 0x84
RESPONSE_FAULT = 0x85


# ============================================================
# NACK reasons
# ============================================================

NACK_REASONS = {
    0x01: "Bad CRC",
    0x02: "Unknown command",
    0x03: "Invalid state",
    0x04: "Lifter is not homed",
    0x05: "Requested value is out of range",
    0x06: "Lifter is busy",
}


# ============================================================
# Lifter states
#
# These MUST match the LifterState values in the Nano firmware.
# Check these against state_machine.hpp.
# ============================================================

LIFTER_STATES = {
    0x00: "Idle",
    0x01: "Homing",
    0x02: "MovingAbsolute",
    0x03: "MovingRelative",
    0x04: "Tracking",
    0x05: "Fault",
}


# ============================================================
# Homing faults
#
# These match HomingResult in homing.hpp.
# ============================================================

HOMING_FAULTS = {
    0x01: "Invalid configuration",
    0x02: "Seek: no movement",
    0x03: "Seek: reverse movement",
    0x04: "Seek timeout",
    0x05: "Backoff: no movement",
    0x06: "Backoff: reverse movement",
    0x07: "Backoff stall",
    0x08: "Backoff timeout",
    0x09: "Zeroing failed",
}


class ProbeLifterSerialNode(Node):

    def __init__(self):
        super().__init__("probe_lifter_serial_node")

        # ----------------------------------------------------
        # Parameters
        # ----------------------------------------------------

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("serial_timeout", 20.0)

        self.port = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baud").value)
        self.serial_timeout = float(
            self.get_parameter("serial_timeout").value
        )

        # ----------------------------------------------------
        # Serial state
        # ----------------------------------------------------

        self.ser = None
        self.lock = threading.Lock()
        self.sequence = 1

        self.connect_serial()

        # ----------------------------------------------------
        # ROS services
        # ----------------------------------------------------

        self.create_service(
            Trigger,
            "probe_lifter/home",
            self.home_cb,
        )

        self.create_service(
            Trigger,
            "probe_lifter/start_tracking",
            self.start_tracking_cb,
        )

        self.create_service(
            Trigger,
            "probe_lifter/stop_tracking",
            self.stop_tracking_cb,
        )

        self.create_service(
            Trigger,
            "probe_lifter/stop",
            self.stop_cb,
        )

        self.create_service(
            Trigger,
            "probe_lifter/get_status",
            self.get_status_cb,
        )

        self.create_service(
            Trigger,
            "probe_lifter/clear_fault",
            self.clear_fault_cb,
        )

        self.create_service(
            Trigger,
            "probe_lifter/ping",
            self.ping_cb,
        )

        # Temporary reuse of SetAngle.
        #
        # This allows us to test commands containing a numeric value
        # without creating new .srv definitions yet.
        #
        # request.angle is treated as the command value.

        self.create_service(
            SetAngle,
            "probe_lifter/move_absolute",
            self.move_absolute_cb,
        )

        self.create_service(
            SetAngle,
            "probe_lifter/move_relative",
            self.move_relative_cb,
        )

        self.create_service(
            SetAngle,
            "probe_lifter/set_standoff",
            self.set_standoff_cb,
        )

        self.get_logger().info("Probe lifter serial node ready")


    # ========================================================
    # Serial connection
    # ========================================================

    def connect_serial(self):

        try:
            self.ser = serial.Serial(
                self.port,
                self.baud,
                timeout=self.serial_timeout,
                write_timeout=self.serial_timeout,
            )

            # Opening a Nano serial port can reset the MCU.
            time.sleep(2.0)

            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()

            self.get_logger().info(
                f"Connected to Nano on {self.port} at {self.baud}"
            )

            return True

        except serial.SerialException as error:

            self.get_logger().error(
                f"Could not open serial port {self.port}: {error}"
            )

            self.ser = None
            return False


    # ========================================================
    # Sequence handling
    # ========================================================

    def next_sequence(self):

        sequence = self.sequence

        self.sequence = (self.sequence + 1) & 0xFF

        if self.sequence == 0:
            self.sequence = 1

        return sequence


    # ========================================================
    # CRC
    # ========================================================

    @staticmethod
    def crc8(data):

        crc = 0x00

        for byte in data:

            crc ^= byte

            for _ in range(8):

                if crc & 0x80:
                    crc = (crc << 1) ^ 0x07
                else:
                    crc <<= 1

                crc &= 0xFF

        return crc


    # ========================================================
    # Packet construction
    # ========================================================

    def construct_packet(
        self,
        command,
        sequence,
        value=0,
        flags=0,
    ):

        packet = bytearray()

        packet.append(START_BYTE)
        packet.append(command)
        packet.append(sequence)

        packet.extend(
            int(value).to_bytes(
                4,
                byteorder="little",
                signed=True,
            )
        )

        packet.append(flags & 0xFF)

        packet.append(
            self.crc8(packet[1:8])
        )

        packet.append(END_BYTE)

        return bytes(packet)


    # ========================================================
    # Packet reception
    # ========================================================

    def receive_packet(self):

        if self.ser is None or not self.ser.is_open:
            raise RuntimeError("Serial port is not open")

        packet = self.ser.read(PACKET_SIZE)

        if len(packet) != PACKET_SIZE:
            raise TimeoutError(
                f"Expected {PACKET_SIZE} bytes, "
                f"received {len(packet)}"
            )

        if packet[0] != START_BYTE:
            raise ValueError(
                f"Invalid start byte: 0x{packet[0]:02X}"
            )

        if packet[9] != END_BYTE:
            raise ValueError(
                f"Invalid end byte: 0x{packet[9]:02X}"
            )

        calculated_crc = self.crc8(packet[1:8])

        if packet[8] != calculated_crc:
            raise ValueError(
                f"CRC mismatch: received 0x{packet[8]:02X}, "
                f"calculated 0x{calculated_crc:02X}"
            )

        command = packet[1]
        sequence = packet[2]

        value = int.from_bytes(
            packet[3:7],
            byteorder="little",
            signed=True,
        )

        flags = packet[7]

        return command, sequence, value, flags


    # ========================================================
    # Low-level transaction
    # ========================================================

    def transact(
        self,
        command,
        value=0,
        flags=0,
        expect_completion=None,
    ):
        """
        Send a command and process the firmware response.

        Returns:
            success
            message
            value
            flags
        """

        if self.ser is None or not self.ser.is_open:

            if not self.connect_serial():
                return (
                    False,
                    "Serial port not available",
                    None,
                    None,
                )

        with self.lock:

            sequence = self.next_sequence()

            packet = self.construct_packet(
                command,
                sequence,
                value,
                flags,
            )

            try:
                # Remove stale data before starting a new transaction.
                self.ser.reset_input_buffer()

                self.ser.write(packet)
                self.ser.flush()

                self.get_logger().debug(
                    f"TX: {packet.hex(' ')}"
                )

                # --------------------------------------------
                # Initial response
                # --------------------------------------------

                (
                    response_command,
                    response_sequence,
                    response_value,
                    response_flags,
                ) = self.receive_packet()

                if response_sequence != sequence:
                    return (
                        False,
                        "Response sequence mismatch",
                        response_value,
                        response_flags,
                    )

                # --------------------------------------------
                # NACK
                # --------------------------------------------

                if response_command == RESPONSE_NACK:

                    reason = NACK_REASONS.get(
                        response_flags,
                        f"Unknown NACK 0x{response_flags:02X}",
                    )

                    return (
                        False,
                        reason,
                        response_value,
                        response_flags,
                    )

                # --------------------------------------------
                # GET_STATUS
                #
                # This command DOES NOT receive an ACK.
                # --------------------------------------------

                if command == CMD_GET_STATUS:

                    if response_command != RESPONSE_STATUS:
                        return (
                            False,
                            (
                                "Expected STATUS, received "
                                f"0x{response_command:02X}"
                            ),
                            response_value,
                            response_flags,
                        )

                    return (
                        True,
                        "Status received",
                        response_value,
                        response_flags,
                    )

                # --------------------------------------------
                # All remaining commands expect ACK first.
                # --------------------------------------------

                if response_command != RESPONSE_ACK:

                    return (
                        False,
                        (
                            "Expected ACK, received "
                            f"0x{response_command:02X}"
                        ),
                        response_value,
                        response_flags,
                    )

                # No completion packet expected.
                if expect_completion is None:

                    return (
                        True,
                        "ACK received",
                        response_value,
                        response_flags,
                    )

                # --------------------------------------------
                # Wait for HOME_COMPLETE / MOVE_COMPLETE /
                # FAULT.
                # --------------------------------------------

                (
                    completion_command,
                    completion_sequence,
                    completion_value,
                    completion_flags,
                ) = self.receive_packet()

                if completion_sequence != sequence:

                    return (
                        False,
                        "Completion sequence mismatch",
                        completion_value,
                        completion_flags,
                    )

                if completion_command == RESPONSE_FAULT:

                    return (
                        False,
                        (
                            "Operation faulted "
                            f"(code 0x{completion_flags:02X})"
                        ),
                        completion_value,
                        completion_flags,
                    )

                if completion_command != expect_completion:

                    return (
                        False,
                        (
                            "Unexpected completion response "
                            f"0x{completion_command:02X}"
                        ),
                        completion_value,
                        completion_flags,
                    )

                return (
                    True,
                    "Operation completed",
                    completion_value,
                    completion_flags,
                )

            except (
                serial.SerialException,
                TimeoutError,
                ValueError,
                RuntimeError,
            ) as error:

                self.get_logger().error(
                    f"Serial transaction failed: {error}"
                )

                return (
                    False,
                    str(error),
                    None,
                    None,
                )


    # ========================================================
    # ROS callbacks
    # ========================================================

    def ping_cb(self, request, response):

        ok, message, _, _ = self.transact(
            CMD_PING
        )

        response.success = ok
        response.message = message

        return response


    def home_cb(self, request, response):

        ok, message, position, fault = self.transact(
            CMD_HOME,
            expect_completion=RESPONSE_HOME_COMPLETE,
        )

        response.success = ok

        if ok:
            response.message = (
                f"Homing complete. Encoder position: {position}"
            )

        elif fault in HOMING_FAULTS:
            response.message = (
                f"Homing failed: {HOMING_FAULTS[fault]} "
                f"(0x{fault:02X}). "
                f"Encoder position: {position}"
            )

        else:
            response.message = message

        return response


    def move_absolute_cb(self, request, response):

        target = int(request.angle)

        ok, message, position, _ = self.transact(
            CMD_MOVE_ABSOLUTE,
            value=target,
            expect_completion=RESPONSE_MOVE_COMPLETE,
        )

        response.success = ok

        if ok:
            response.message = (
                f"Move complete. Encoder position: {position}"
            )
        else:
            response.message = message

        return response


    def move_relative_cb(self, request, response):

        movement = int(request.angle)

        ok, message, position, _ = self.transact(
            CMD_MOVE_RELATIVE,
            value=movement,
            expect_completion=RESPONSE_MOVE_COMPLETE,
        )

        response.success = ok

        if ok:
            response.message = (
                f"Move complete. Encoder position: {position}"
            )
        else:
            response.message = message

        return response


    def start_tracking_cb(self, request, response):

        ok, message, _, _ = self.transact(
            CMD_START_TRACKING
        )

        response.success = ok
        response.message = message

        return response


    def stop_tracking_cb(self, request, response):

        ok, message, _, _ = self.transact(
            CMD_STOP_TRACKING
        )

        response.success = ok
        response.message = message

        return response


    def stop_cb(self, request, response):

        ok, message, _, _ = self.transact(
            CMD_STOP
        )

        response.success = ok
        response.message = message

        return response


    def clear_fault_cb(self, request, response):

        ok, message, _, _ = self.transact(
            CMD_CLEAR_FAULT
        )

        response.success = ok
        response.message = message

        return response


    def get_status_cb(self, request, response):

        ok, message, position, state = self.transact(
            CMD_GET_STATUS
        )

        response.success = ok

        if ok:

            state_name = LIFTER_STATES.get(
                state,
                f"Unknown(0x{state:02X})",
            )

            response.message = (
                f"State: {state_name} | "
                f"Encoder position: {position}"
            )

        else:
            response.message = message

        return response


    def set_standoff_cb(self, request, response):

        standoff_mm = int(request.angle)

        ok, message, _, _ = self.transact(
            CMD_SET_STANDOFF,
            value=standoff_mm,
        )

        response.success = ok

        if ok:
            response.message = (
                f"Stand-off set to {standoff_mm} mm"
            )
        else:
            response.message = message

        return response


# ============================================================
# Main
# ============================================================

def main(args=None):

    rclpy.init(args=args)

    node = ProbeLifterSerialNode()

    try:
        rclpy.spin(node)

    finally:

        if node.ser is not None and node.ser.is_open:
            node.ser.close()

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()


