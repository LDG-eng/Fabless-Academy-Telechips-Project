#!/usr/bin/env python3
"""Bridge AI-G DMS JSON results to VCP CAN commands."""

import argparse
import json
import select
import socket
import struct
import sys
import time


CAN_FRAME = struct.Struct("=IB3x8s")
CAN_MTU = CAN_FRAME.size
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x000007FF

CAN_EMERGENCY = 0x101
CAN_TAIL_LIGHT = 0x102
CAN_MOTOR_SPEED = 0x104
CAN_LCD_STATUS = 0x107
CAN_DMS_STATUS = 0x110
CAN_DMS_RESET = 0x111

ACTION_ON = 0x01
ACTION_OFF = 0x02
MAX_JSON_LINE = 8192


def _integer_field(message, name, minimum, maximum):
    value = message.get(name)
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError("{} must be an integer in {}..{}".format(
            name, minimum, maximum))
    return value


def _speed_command(speed_kph):
    speed_kph = max(0.0, min(80.0, speed_kph))
    return int(speed_kph * 100.0 / 80.0 + 0.5)


class DMSController:
    """Translate DMS output to a latched alert level and VCP commands."""

    def __init__(self, base_speed_kph):
        if not 0.0 <= base_speed_kph <= 80.0:
            raise ValueError("base speed must be between 0 and 80 kph")
        self.base_speed_kph = base_speed_kph
        self.dms_state = 0
        self.alert_level = 0
        self.reset_ready = 0
        self.latched_level = 0

    def update(self, message):
        state = _integer_field(message, "dms_state", 0, 3)
        reported_level = _integer_field(message, "alert_level", 0, 4)
        ready = _integer_field(message, "reset_ready", 0, 1)

        self.dms_state = state
        if reported_level >= 2:
            self.latched_level = max(self.latched_level, reported_level)

        if self.latched_level >= 2:
            self.alert_level = self.latched_level
        else:
            self.alert_level = reported_level

        self.reset_ready = int(
            self.alert_level >= 2 and state == 1 and ready == 1)

    def reset_from_button(self):
        if (self.alert_level < 2 or self.dms_state != 1 or
                self.reset_ready != 1):
            return False

        self.alert_level = 0
        self.latched_level = 0
        self.reset_ready = 0
        return True

    def commands(self):
        level = self.alert_level
        if level == 0:
            speed_kph = self.base_speed_kph
        elif level == 1:
            speed_kph = self.base_speed_kph
        elif level == 2:
            speed_kph = self.base_speed_kph * 0.5
        elif level == 3:
            speed_kph = self.base_speed_kph * 0.25
        else:
            speed_kph = 0.0

        return {
            CAN_EMERGENCY: bytes((
                ACTION_ON if level >= 3 else ACTION_OFF,)),
            CAN_TAIL_LIGHT: bytes((
                ACTION_ON if level >= 2 else ACTION_OFF,)),
            CAN_MOTOR_SPEED: bytes((_speed_command(speed_kph),)),
            CAN_LCD_STATUS: bytes((level,)),
            CAN_DMS_STATUS: bytes((
                self.dms_state, level, self.reset_ready)),
        }


def _send_can_frame(can_socket, can_id, data):
    if len(data) > 8:
        raise ValueError("CAN payload exceeds 8 bytes")
    frame = CAN_FRAME.pack(can_id, len(data), data.ljust(8, b"\x00"))
    sent = can_socket.send(frame)
    if sent != CAN_MTU:
        raise OSError("short CAN frame write: {} of {} bytes".format(
            sent, CAN_MTU))


class DMSBridge:
    def __init__(self, can_socket, controller):
        self.can_socket = can_socket
        self.controller = controller
        self.last_outputs = None
        self.tcp_socket = None
        self.tcp_buffer = bytearray()
        self.next_connect_at = 0.0

    def _send_outputs(self, force=False):
        outputs = self.controller.commands()
        controls = tuple(
            (can_id, outputs[can_id])
            for can_id in (CAN_TAIL_LIGHT, CAN_EMERGENCY,
                           CAN_MOTOR_SPEED, CAN_LCD_STATUS))
        if force or controls != self.last_outputs:
            for can_id, data in controls:
                _send_can_frame(self.can_socket, can_id, data)
            self.last_outputs = controls

        _send_can_frame(self.can_socket, CAN_DMS_STATUS,
                        outputs[CAN_DMS_STATUS])

    def _connect_ai(self, host, port):
        if self.tcp_socket is not None or time.monotonic() < self.next_connect_at:
            return
        self.next_connect_at = time.monotonic() + 2.0
        candidate = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        candidate.settimeout(1.0)
        try:
            candidate.connect((host, port))
            candidate.setblocking(False)
            self.tcp_socket = candidate
            self.tcp_buffer.clear()
            print("[DMS] Connected to AI-G {}:{}".format(host, port),
                  file=sys.stderr)
        except OSError as error:
            candidate.close()
            print("[DMS] AI-G connection failed: {}".format(error),
                  file=sys.stderr)

    def _disconnect_ai(self, reason):
        if self.tcp_socket is not None:
            self.tcp_socket.close()
            self.tcp_socket = None
        self.tcp_buffer.clear()
        self.next_connect_at = time.monotonic() + 2.0
        print("[DMS] AI-G disconnected: {}".format(reason), file=sys.stderr)

    def _handle_json_line(self, line):
        try:
            message = json.loads(line.decode("utf-8"))
            if not isinstance(message, dict):
                raise ValueError("JSON result must be an object")
            self.controller.update(message)
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
            print("[DMS] Ignoring invalid result: {}".format(error),
                  file=sys.stderr)
            return

        self._send_outputs()

    def _read_ai(self):
        try:
            data = self.tcp_socket.recv(4096)
        except BlockingIOError:
            return
        if not data:
            self._disconnect_ai("peer closed the connection")
            return

        self.tcp_buffer.extend(data)
        if len(self.tcp_buffer) > MAX_JSON_LINE and b"\n" not in self.tcp_buffer:
            self._disconnect_ai("JSON line exceeds size limit")
            return

        while b"\n" in self.tcp_buffer:
            line, _, remainder = self.tcp_buffer.partition(b"\n")
            self.tcp_buffer = bytearray(remainder)
            if len(line) > MAX_JSON_LINE:
                print("[DMS] Ignoring oversized JSON result", file=sys.stderr)
                continue
            if line:
                self._handle_json_line(line)

    def _read_can(self):
        try:
            frame = self.can_socket.recv(CAN_MTU)
        except BlockingIOError:
            return
        if len(frame) != CAN_MTU:
            print("[DMS] Ignoring malformed CAN frame", file=sys.stderr)
            return

        can_id, data_length, data = CAN_FRAME.unpack(frame)
        if can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG):
            return
        if (can_id & CAN_SFF_MASK) != CAN_DMS_RESET or data_length != 1:
            return
        if data[0] != ACTION_ON or not self.controller.reset_from_button():
            return

        self._send_outputs(force=True)
        print("[DMS] Reset accepted from VCP button", file=sys.stderr)

    def run(self, host, port):
        self._send_outputs(force=True)
        while True:
            self._connect_ai(host, port)
            readers = [self.can_socket]
            if self.tcp_socket is not None:
                readers.append(self.tcp_socket)

            readable, _, _ = select.select(readers, [], [], 0.5)
            for ready_socket in readable:
                if ready_socket is self.can_socket:
                    self._read_can()
                elif ready_socket is self.tcp_socket:
                    self._read_ai()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--can-interface", default="can0")
    parser.add_argument("--ai-host", required=True,
                        help="AI-G address running the JSON result server")
    parser.add_argument("--ai-port", type=int, default=9998)
    parser.add_argument("--base-speed", type=float, default=40.0,
                        help="initial speed in kph (0..80; default: 40)")
    args = parser.parse_args()

    if not 1 <= args.ai_port <= 65535:
        parser.error("--ai-port must be between 1 and 65535")
    try:
        controller = DMSController(args.base_speed)
    except ValueError as error:
        parser.error(str(error))

    can_socket = socket.socket(socket.PF_CAN, socket.SOCK_RAW,
                                socket.CAN_RAW)
    try:
        can_socket.bind((args.can_interface,))
        can_socket.setblocking(False)
        print("[DMS] CAN interface {}".format(args.can_interface),
              file=sys.stderr)
        DMSBridge(can_socket, controller).run(args.ai_host, args.ai_port)
    except (OSError, KeyboardInterrupt) as error:
        if isinstance(error, KeyboardInterrupt):
            print("\n[DMS] Stopped", file=sys.stderr)
            return 0
        print("[DMS] Bridge failed: {}".format(error), file=sys.stderr)
        return 1
    finally:
        can_socket.close()


if __name__ == "__main__":
    sys.exit(main())
