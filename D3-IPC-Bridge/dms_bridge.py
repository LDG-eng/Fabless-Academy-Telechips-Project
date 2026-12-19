#!/usr/bin/env python3
"""Bridge AI-G DMS JSON to the VCP CAN interface through the D3 IPC device."""

import argparse
import json
import math
import os
import select
import socket
import sys
import threading
import time

from Library import IPC_Library as ipc


IPC_SYNC = bytes((ipc.IPC_SYNC, ipc.IPC_START1, ipc.IPC_START2))
IPC_HEADER_SIZE = 9
IPC_CRC_SIZE = ipc.IPC_PACKET_CRC_SIZE
MAX_JSON_LINE = 32768

CAN_EMERGENCY = 0x101
CAN_TAIL_LIGHT = 0x102
CAN_MOTOR_SPEED = 0x104
CAN_LCD_STATUS = 0x107
CAN_DMS_STATUS = 0x110
CAN_DMS_RESET = 0x111

ACTION_ON = 0x01
ACTION_OFF = 0x02


def _speed_command(speed_kph):
    speed_kph = max(0.0, min(80.0, speed_kph))
    return max(0, min(0x64, int(speed_kph * 100.0 / 80.0 + 0.5)))


class IPCStreamDecoder:
    """Reassemble IPC frames from a byte stream and validate their CRC."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []

        while True:
            start = self.buffer.find(IPC_SYNC)
            if start < 0:
                # Preserve a possible partial sync marker at the end.
                keep = min(len(self.buffer), len(IPC_SYNC) - 1)
                if keep:
                    del self.buffer[:-keep]
                else:
                    self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < IPC_HEADER_SIZE:
                break

            data_length = (self.buffer[7] << 8) | self.buffer[8]
            packet_size = IPC_HEADER_SIZE + data_length
            total_size = packet_size + IPC_CRC_SIZE
            if (data_length < 4 or
                    total_size > ipc.IPC_MAX_PACKET_SIZE):
                del self.buffer[0]
                continue
            if len(self.buffer) < total_size:
                break

            packet = bytes(self.buffer[:total_size])
            crc_received = (packet[packet_size] << 8) | packet[packet_size + 1]
            crc_calculated = ipc.IPC_CalcCrc16(packet, packet_size, 0)
            del self.buffer[:total_size]
            if crc_received == crc_calculated:
                frames.append(packet)

        return frames


class D3DMSBridge:
    def __init__(self, ai_host, ai_port, base_speed, channel_mask,
                 ai_timeout, device="/dev/tcc_ipc_micom"):
        if not math.isfinite(base_speed) or not 0.0 <= base_speed <= 80.0:
            raise ValueError("base speed must be between 0 and 80 kph")
        if not 1 <= channel_mask <= 0xFF:
            raise ValueError("channel mask must be between 1 and 255")
        if not 1 <= ai_port <= 65535:
            raise ValueError("AI-G port must be between 1 and 65535")
        if not math.isfinite(ai_timeout) or ai_timeout <= 0.0:
            raise ValueError("AI timeout must be greater than zero")

        self.ai_host = ai_host
        self.ai_port = ai_port
        self.base_speed = base_speed
        self.channel_mask = channel_mask
        self.ai_timeout = ai_timeout
        self.device = device

        self.sndfile = open(device, "wb", buffering=0)
        self.ipc_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.latched_level = 0
        self.dms_state = 0
        self.reset_ready = 0
        self.forward_since = None
        self.last_sent = None
        self.last_ai_at = None
        self.stale_stop_sent = False
        self.stop_event = threading.Event()

    def close(self):
        self.stop_event.set()
        self.sndfile.close()

    def send_can(self, can_id, data):
        payload = bytes(data)
        if not 0 <= can_id <= 0x7FF:
            raise ValueError("CAN ID must be an 11-bit standard ID")
        if not 1 <= len(payload) <= 8:
            raise ValueError("CAN payload must contain 1..8 bytes")

        packet_size = IPC_HEADER_SIZE + 4 + len(payload)
        packet = bytearray(packet_size + IPC_CRC_SIZE)
        packet[0:3] = IPC_SYNC
        packet[3:5] = ipc.TCC_IPC_CMD_CA72_EDUCATION_CAN_DEMO.to_bytes(2, "big")
        packet[5:7] = ipc.IPC_IPC_CMD_CA72_EDUCATION_CAN_DEMO_START.to_bytes(2, "big")
        packet[7:9] = (4 + len(payload)).to_bytes(2, "big")
        packet[9] = self.channel_mask
        packet[10] = 0
        packet[11:13] = can_id.to_bytes(2, "big")
        packet[13:packet_size] = payload
        checksum = ipc.IPC_CalcCrc16(packet, packet_size, 0)
        packet[packet_size:packet_size + IPC_CRC_SIZE] = checksum.to_bytes(2, "big")

        with self.ipc_lock:
            remaining = memoryview(packet)
            while remaining:
                written = self.sndfile.write(remaining)
                if written is None or written <= 0:
                    raise OSError("failed to write complete IPC packet")
                remaining = remaining[written:]
            self.sndfile.flush()

    def _outputs(self, level):
        if level <= 1:
            speed = _speed_command(self.base_speed)
        elif level == 2:
            speed = _speed_command(self.base_speed * 0.5)
        elif level == 3:
            speed = _speed_command(self.base_speed * 0.25)
        else:
            speed = 0

        return (
            (CAN_MOTOR_SPEED, bytes((speed,))),
            (CAN_TAIL_LIGHT, bytes((ACTION_ON if level >= 2 else ACTION_OFF,))),
            (CAN_EMERGENCY, bytes((ACTION_ON if level >= 3 else ACTION_OFF,))),
            (CAN_LCD_STATUS, bytes((level,))),
            (CAN_DMS_STATUS, bytes((self.dms_state, level, self.reset_ready))),
        )

    def apply_outputs(self, force=False):
        outputs = self._outputs(self.latched_level)
        signature = (self.dms_state, self.latched_level, self.reset_ready)
        if not force and signature == self.last_sent:
            return

        for can_id, payload in outputs:
            self.send_can(can_id, payload)
        self.last_sent = signature
        print(
            "[D3->VCP] state={} level={} reset_ready={} speed=0x{:02X} "
            "tail={} hazard={}".format(
                self.dms_state, self.latched_level, self.reset_ready,
                outputs[0][1][0], outputs[1][1][0], outputs[2][1][0]),
            flush=True)

    @staticmethod
    def _validate_ai_message(message):
        if not isinstance(message, dict):
            raise ValueError("AI-G JSON must be an object")

        values = {}
        for field, minimum, maximum in (
                ("dms_state", 0, 3),
                ("alert_level", 0, 4),
                ("reset_ready", 0, 1)):
            value = message.get(field)
            if type(value) is not int or not minimum <= value <= maximum:
                raise ValueError(
                    "{} must be an integer in {}..{}".format(
                        field, minimum, maximum))
            values[field] = value
        return values

    def handle_ai_json(self, line):
        try:
            message = json.loads(line.decode("utf-8"))
            values = self._validate_ai_message(message)
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
            print("[AI-G] Invalid JSON result: {}".format(error),
                  file=sys.stderr, flush=True)
            return False

        print("[AI-G RX] {}".format(json.dumps(
            message, ensure_ascii=False, separators=(",", ":"))), flush=True)
        self.last_ai_at = time.monotonic()
        self.stale_stop_sent = False

        with self.state_lock:
            self.dms_state = values["dms_state"]
            if self.dms_state == 1:
                if self.forward_since is None:
                    self.forward_since = self.last_ai_at
            else:
                self.forward_since = None

            reported_level = values["alert_level"]
            if self.latched_level >= 2:
                self.latched_level = max(self.latched_level, reported_level)
            else:
                self.latched_level = reported_level

            recovered = (
                self.forward_since is not None and
                self.last_ai_at - self.forward_since >= 1.0)
            self.reset_ready = int(
                self.latched_level >= 2 and
                self.dms_state == 1 and
                (values["reset_ready"] == 1 or recovered))
            self.apply_outputs()
        return True

    def _handle_ipc_frame(self, packet):
        cmd1 = (packet[3] << 8) | packet[4]
        cmd2 = (packet[5] << 8) | packet[6]
        if (cmd1 != ipc.TCC_IPC_CMD_CA72_EDUCATION_CAN_DEMO or
                cmd2 != ipc.IPC_IPC_CMD_CA72_EDUCATION_CAN_DEMO_START):
            return

        data_length = (packet[7] << 8) | packet[8]
        data = packet[IPC_HEADER_SIZE:IPC_HEADER_SIZE + data_length]
        if len(data) < 5 or not (data[0] & self.channel_mask):
            return

        can_id = (data[2] << 8) | data[3]
        payload = data[4:]
        if can_id != CAN_DMS_RESET or not payload or payload[0] != ACTION_ON:
            return

        with self.state_lock:
            print(
                "[VCP->D3] Reset event received; level={} state={} ready={}".format(
                    self.latched_level, self.dms_state, self.reset_ready),
                flush=True)
            if (self.latched_level >= 2 and self.dms_state == 1 and
                    self.reset_ready == 1):
                self.latched_level = 0
                self.reset_ready = 0
                self.apply_outputs(force=True)
                print("[D3] Reset accepted; base speed restored", flush=True)

    def ipc_receive_loop(self):
        fd = None
        try:
            fd = os.open(self.device, os.O_RDWR | os.O_NONBLOCK)
            decoder = IPCStreamDecoder()
            while not self.stop_event.is_set():
                readable, _, _ = select.select([fd], [], [], 0.5)
                if not readable:
                    continue
                chunk = os.read(fd, ipc.IPC_MAX_PACKET_SIZE)
                if not chunk:
                    continue
                for packet in decoder.feed(chunk):
                    self._handle_ipc_frame(packet)
        except OSError as error:
            if not self.stop_event.is_set():
                print("[IPC] Receive failed: {}".format(error),
                      file=sys.stderr, flush=True)
                self.stop_event.set()
        finally:
            if fd is not None:
                os.close(fd)

    def _stop_on_stale_ai(self):
        if (self.last_ai_at is None or self.stale_stop_sent or
                time.monotonic() - self.last_ai_at <= self.ai_timeout):
            return

        with self.state_lock:
            self.dms_state = 0
            self.forward_since = None
            self.latched_level = 4
            self.reset_ready = 0
            self.apply_outputs(force=True)
            self.stale_stop_sent = True
        print(
            "[WARN] No AI-G JSON for {:.1f}s; emergency stop latched".format(
                self.ai_timeout),
            file=sys.stderr, flush=True)

    def run(self):
        rx_thread = threading.Thread(
            target=self.ipc_receive_loop, name="ipc-rx", daemon=True)
        rx_thread.start()
        tcp_buffer = bytearray()

        try:
            while not self.stop_event.is_set():
                tcp_socket = None
                try:
                    print("[D3] Connecting to AI-G {}:{} ...".format(
                        self.ai_host, self.ai_port), flush=True)
                    tcp_socket = socket.create_connection(
                        (self.ai_host, self.ai_port), timeout=5.0)
                    tcp_socket.setblocking(False)
                    print("[D3] Connected to AI-G", flush=True)
                    tcp_buffer.clear()

                    while not self.stop_event.is_set():
                        readable, _, _ = select.select(
                            [tcp_socket], [], [], 0.5)
                        self._stop_on_stale_ai()
                        if not readable:
                            continue

                        chunk = tcp_socket.recv(4096)
                        if not chunk:
                            print("[D3] AI-G closed the connection",
                                  file=sys.stderr, flush=True)
                            break
                        tcp_buffer.extend(chunk)
                        if (len(tcp_buffer) > MAX_JSON_LINE and
                                b"\n" not in tcp_buffer):
                            raise ValueError("AI-G JSON line exceeds size limit")

                        while b"\n" in tcp_buffer:
                            line, _, remainder = tcp_buffer.partition(b"\n")
                            tcp_buffer = bytearray(remainder)
                            if len(line) > MAX_JSON_LINE:
                                print("[AI-G] Ignoring oversized JSON result",
                                      file=sys.stderr, flush=True)
                            elif line:
                                self.handle_ai_json(line)
                except (OSError, ValueError) as error:
                    print("[D3] AI-G connection error: {}".format(error),
                          file=sys.stderr, flush=True)
                finally:
                    if tcp_socket is not None:
                        tcp_socket.close()
                self._stop_on_stale_ai()
                if not self.stop_event.is_set():
                    time.sleep(1.0)
        finally:
            self.stop_event.set()
            rx_thread.join(timeout=1.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ai-host", required=True, help="AI-G board IP")
    parser.add_argument("--ai-port", type=int, default=9998)
    parser.add_argument("--base-speed", type=float, default=40.0,
                        help="base speed in kph (0..80)")
    parser.add_argument("--channel-mask", type=lambda value: int(value, 0),
                        default=0x01,
                        help="IPC CAN channel bitmask (default: 0x01)")
    parser.add_argument("--ai-timeout", type=float, default=2.0,
                        help="seconds without AI-G JSON before emergency stop")
    parser.add_argument("--device", default="/dev/tcc_ipc_micom",
                        help="D3 IPC device path")
    args = parser.parse_args()

    try:
        bridge = D3DMSBridge(
            args.ai_host, args.ai_port, args.base_speed,
            args.channel_mask, args.ai_timeout, args.device)
    except (OSError, ValueError) as error:
        parser.error(str(error))

    try:
        bridge.run()
    except KeyboardInterrupt:
        print("\n[D3] Stopping", file=sys.stderr, flush=True)
    finally:
        bridge.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
