"""Monitor the UR Primary Interface (port 30001) for error/log messages.

Runs a blocking socket read loop in a background thread and invokes a
callback for every error-class robot message (text, popup, safety, error
code, runtime exception). Decoding is ported from test_catch_error.py.
"""

import logging
import socket
import struct
import threading
import time
from datetime import datetime


logger = logging.getLogger(__name__)

PRIMARY_PORT = 30001
ROBOT_MESSAGE = 20
MAX_PACKET_SIZE = 32 * 1024 * 1024

MESSAGE_TYPES = {
    0: "text",
    1: "program label",
    2: "popup",
    3: "version",
    5: "safety",
    6: "error",
    7: "key",
    9: "request value",
    10: "runtime exception",
}

MESSAGE_LEVELS = {
    0: "INFO",
    1: "WARNING",
    2: "ERROR",
    3: "VIOLATION",
    4: "FAULT",
}

# Message types worth forwarding to clients as errors/faults.
# Type 0 (text) is excluded: the robot emits type-0 text as normal script
# echoes (servo_stop, movej, "Target q:", joint targets) during pause/home,
# which are not faults. Real faults arrive as popup/safety/error/runtime types.
ERROR_MESSAGE_TYPES = {2, 5, 6, 10}


def recv_exact(sock: socket.socket, size: int, stop_event: threading.Event) -> bytes:
    """Receive exactly size bytes, or raise if the connection closes/stops."""
    chunks = bytearray()
    while len(chunks) < size:
        if stop_event.is_set():
            raise ConnectionError("primary monitor stopping")
        try:
            chunk = sock.recv(size - len(chunks))
        except socket.timeout:
            continue
        if not chunk:
            raise ConnectionError("robot closed the Primary Interface connection")
        chunks.extend(chunk)
    return bytes(chunks)


def recv_packet(sock: socket.socket, stop_event: threading.Event) -> bytes:
    """Read one length-prefixed Primary Interface packet."""
    header = recv_exact(sock, 4, stop_event)
    packet_size = struct.unpack(">I", header)[0]
    if packet_size < 5 or packet_size > MAX_PACKET_SIZE:
        raise ValueError(f"invalid Primary Interface packet size: {packet_size}")
    return recv_exact(sock, packet_size - 4, stop_event)


def decode_text(data: bytes) -> str:
    """Decode UR text fields while removing trailing NUL bytes."""
    return data.rstrip(b"\0").decode("utf-8", errors="replace").strip()


def decode_robot_message(payload: bytes) -> dict:
    """Decode a ROBOT_MESSAGE packet into a structured dict."""
    if len(payload) < 10:
        return {
            "message_type": -1,
            "kind": "malformed",
            "source": None,
            "robot_timestamp": 0,
            "level": None,
            "text": f"malformed robot message ({len(payload)} bytes)",
        }

    timestamp, source, message_type = struct.unpack_from(">QBB", payload)
    body = payload[10:]
    kind = MESSAGE_TYPES.get(message_type, f"type {message_type}")
    level_name = None
    details = ""

    try:
        if message_type == 0:  # Text message
            details = decode_text(body)

        elif message_type == 2 and len(body) >= 4:  # Popup
            warning, error, blocking, title_size = struct.unpack_from(">BBBB", body)
            title_end = 4 + title_size
            title = decode_text(body[4:title_end])
            text = decode_text(body[title_end:])
            flags = [
                name
                for enabled, name in (
                    (warning, "warning"),
                    (error, "error"),
                    (blocking, "blocking"),
                )
                if enabled
            ]
            details = f"{title}: {text}" if title else text
            if flags:
                details += f" [{', '.join(flags)}]"

        elif message_type in (5, 6) and len(body) >= 20:
            # Safety and error-code messages share this layout.
            code, argument, level, data_type, data = struct.unpack_from(
                ">iiiII", body
            )
            level_name = MESSAGE_LEVELS.get(level, str(level))
            text = decode_text(body[20:])
            details = (
                f"code={code} argument={argument} "
                f"data_type={data_type} data={data}"
            )
            if text:
                details += f": {text}"

        elif message_type == 10 and len(body) >= 8:  # Runtime/script exception
            line, column = struct.unpack_from(">ii", body)
            details = f"line={line} column={column}: {decode_text(body[8:])}"

        else:
            details = decode_text(body)
            if not details:
                details = f"{len(body)} binary payload bytes"
    except (struct.error, IndexError):
        details = f"malformed payload ({len(body)} bytes)"

    return {
        "message_type": message_type,
        "kind": kind,
        "source": source,
        "robot_timestamp": timestamp,
        "level": level_name,
        "text": details,
    }


class PrimaryMonitor:
    """Background thread that reads the Primary Interface and reports errors."""

    def __init__(self, robot_ip: str, on_error, reconnect_delay: float = 2.0):
        self.robot_ip = robot_ip
        self.on_error = on_error  # callback(error_dict); must be thread-safe
        self.reconnect_delay = reconnect_delay
        self._stop_event = threading.Event()
        self._thread = None

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run, name="primary-monitor", daemon=True
        )
        self._thread.start()
        logger.info("PrimaryMonitor started for %s:%d", self.robot_ip, PRIMARY_PORT)

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        logger.info("PrimaryMonitor stopped")

    def _run(self):
        while not self._stop_event.is_set():
            try:
                logger.info(
                    "PrimaryMonitor connecting to %s:%d", self.robot_ip, PRIMARY_PORT
                )
                with socket.create_connection(
                    (self.robot_ip, PRIMARY_PORT), timeout=5
                ) as sock:
                    sock.settimeout(1)
                    logger.info("PrimaryMonitor connected")
                    while not self._stop_event.is_set():
                        packet = recv_packet(sock, self._stop_event)
                        if packet[0] != ROBOT_MESSAGE:
                            continue
                        robot_message_type = packet[10] if len(packet) > 10 else -1
                        if robot_message_type not in ERROR_MESSAGE_TYPES:
                            continue
                        error = decode_robot_message(packet[1:])
                        error["received_at"] = (
                            datetime.now().astimezone().isoformat(timespec="seconds")
                        )
                        logger.error(
                            "PrimaryMonitor error: %s [%s] %s",
                            error["kind"], error["level"], error["text"],
                        )
                        try:
                            self.on_error(error)
                        except Exception as exc:
                            logger.warning(
                                "PrimaryMonitor on_error callback failed: %s", exc
                            )
            except ConnectionError as exc:
                if self._stop_event.is_set():
                    break
                logger.warning("PrimaryMonitor connection error: %s", exc)
            except (OSError, ValueError) as exc:
                logger.warning("PrimaryMonitor socket error: %s", exc)
            if self._stop_event.is_set():
                break
            time.sleep(self.reconnect_delay)
