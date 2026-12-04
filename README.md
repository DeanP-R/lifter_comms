# Lead screw ROS 2 serial bridge

The new `lead_screw_node.py` executable owns the port exclusively and expects firmware version 2.1.1 from Lead-Screw-State-Machine commit `298e683721bf8e8b4a2575d96d2ab6381a022049`. The existing servo executable and its service definitions remain available.

The bridge exposes `lifter/command`, `lifter/events` and `lifter/telemetry`. A queued service reply means the request was transmitted. Correlate subsequent events by sequence, allowing completion to arrive before ACK. Event codes and flags follow the firmware protocol. Host event `0xe0` signals a transport or response failure. A new UART session checks version and status, stops any inherited activity, reads the last accepted motion sequence and encoder scale, then subscribes to telemetry. The bridge sends PING regularly while connected. It drops pending operations and attempts STOP on timeouts or transport errors. Firmware's independent link lease remains authoritative.

HOME has a 17 s host window covering seek, both settles and backoff. The candidate requires the named sequence and explicit operator confirmation. Positioning remains active through firmware settling and succeeds only on MOVE_COMPLETE. This bridge never writes firmware commissioning gates. Telemetry uses the firmware homed and fresh flags with the diagnostic scale. Timestamps are ROS receipt times. Wire samples can repeat a sensor measurement.

Use a single controller for this serial device. The ROS command service assumes a trusted ROS graph and should only be exposed to authorized operators.
