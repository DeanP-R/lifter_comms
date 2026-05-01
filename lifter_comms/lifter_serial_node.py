#!/usr/bin/env python3

import threading
import time

import rclpy
from rclpy.node import Node

from std_srvs.srv import Trigger
from lifter_comms.srv import SetAngle

import serial


START = 0xAA
END = 0x55

CMD_SET_ANGLE = 0x01
CMD_SET_MODE = 0x02
CMD_STOP = 0x03
CMD_HEARTBEAT = 0x10
CMD_GET_STATUS = 0x20

CMD_ACK = 0xF0
CMD_STATUS = 0xF1

MODE_SCAN = 0x00
MODE_CALIBRATE = 0x01


class ProbeLifterSerialNode(Node):
    def __init__(self):
        super().__init__("probe_lifter_serial_node")

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("serial_timeout", 0.25)

        self.port = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baud").value)
        self.serial_timeout = float(self.get_parameter("serial_timeout").value)

        self.lock = threading.Lock()
        self.ser = None

        self.connect_serial()

        self.create_service(SetAngle, "probe_lifter/set_angle", self.set_angle_cb)        
        self.create_service(Trigger, "probe_lifter/scan", self.scan_cb)
        self.create_service(Trigger, "probe_lifter/calibrate", self.calibrate_cb)
        self.create_service(Trigger, "probe_lifter/stop", self.stop_cb)
        self.create_service(Trigger, "probe_lifter/heartbeat", self.heartbeat_cb)
        self.create_service(Trigger, "probe_lifter/get_status", self.get_status_cb)

        self.get_logger().info("Probe lifter serial node ready")

    def connect_serial(self):
        try:
            self.ser = serial.Serial(
                self.port,
                self.baud,
                timeout=self.serial_timeout,
                write_timeout=self.serial_timeout,
            )

            time.sleep(2.0)  # Nano may reset when serial opens
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()

            self.get_logger().info(f"Connected to Nano on {self.port} at {self.baud}")

        except serial.SerialException as e:
            self.get_logger().error(f"Could not open serial port {self.port}: {e}")
            self.ser = None

    def make_packet(self, cmd: int, value: int) -> bytes:
        checksum = cmd ^ value
        return bytes([START, cmd, value, checksum, END])

    def read_packet(self):
        """
        Reads one valid 5-byte framed packet.
        Returns:
            (cmd, value) if valid
            None if timeout or invalid
        """
        start_time = time.time()

        while time.time() - start_time < self.serial_timeout:
            b = self.ser.read(1)

            if not b:
                return None

            if b[0] != START:
                continue

            rest = self.ser.read(4)

            if len(rest) != 4:
                return None

            cmd, value, checksum, end = rest

            if end != END:
                return None

            if (cmd ^ value) != checksum:
                return None

            return cmd, value

        return None

    def send_command(self, cmd: int, value: int, expect_status: bool = False):
        """
        Sends command to Nano and waits for ACK.
        Optionally also captures status response.
        """
        if self.ser is None or not self.ser.is_open:
            self.connect_serial()

        if self.ser is None:
            return False, "Serial port not available", None

        packet = self.make_packet(cmd, value)

        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write(packet)
                self.ser.flush()

                ack_ok = False
                status_value = None
                messages = []

                deadline = time.time() + 1.0

                while time.time() < deadline:
                    response = self.read_packet()

                    if response is None:
                        continue

                    rx_cmd, rx_value = response

                    if rx_cmd == CMD_ACK:
                        if rx_value == 0:
                            messages.append("ACK fail")
                            return False, "; ".join(messages), status_value

                        ack_ok = True
                        messages.append(f"ACK ok for command 0x{rx_value:02X}")

                    elif rx_cmd == CMD_STATUS or rx_cmd == CMD_GET_STATUS:
                        status_value = rx_value
                        messages.append(f"status angle={rx_value}")

                    else:
                        messages.append(f"unexpected response cmd=0x{rx_cmd:02X}, value={rx_value}")

                    if ack_ok and not expect_status:
                        return True, "; ".join(messages), status_value

                    if ack_ok and expect_status and status_value is not None:
                        return True, "; ".join(messages), status_value

                if ack_ok:
                    return True, "; ".join(messages), status_value

                return False, "No ACK received", status_value

            except serial.SerialException as e:
                self.get_logger().error(f"Serial error: {e}")
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                return False, f"Serial error: {e}", None

    def set_angle_cb(self, request, response):
        angle = int(request.angle)

        if angle < 0 or angle > 180:
            response.success = False
            response.message = "Angle must be 0-180 degrees"
            return response

        ok, msg, _ = self.send_command(CMD_SET_ANGLE, angle)

        response.success = ok
        response.message = msg
        return response

    def scan_cb(self, request, response):
        ok, msg, _ = self.send_command(CMD_SET_MODE, MODE_SCAN)

        response.success = ok
        response.message = msg
        return response

    def calibrate_cb(self, request, response):
        ok, msg, _ = self.send_command(CMD_SET_MODE, MODE_CALIBRATE)

        response.success = ok
        response.message = msg
        return response

    def stop_cb(self, request, response):
        ok, msg, _ = self.send_command(CMD_STOP, 0)

        response.success = ok
        response.message = msg
        return response

    def heartbeat_cb(self, request, response):
        ok, msg, _ = self.send_command(CMD_HEARTBEAT, 0)

        response.success = ok
        response.message = msg
        return response

    def get_status_cb(self, request, response):
        ok, msg, angle = self.send_command(CMD_GET_STATUS, 0, expect_status=True)

        response.success = ok

        if angle is not None:
            response.message = f"Current angle: {angle} deg | {msg}"
        else:
            response.message = msg

        return response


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