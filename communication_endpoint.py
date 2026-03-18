import logging
import os
import queue
import threading
import time
from typing import Any, List, Optional, TypeVar

import psutil
from pymavlink import mavutil

from communication.signals.message_codec import (
    MESSAGE_ID,
    VERSION,
    SignalMessage,
    build_mavlink_message,
    parse_mavlink_message,
)

mavutil.set_dialect("ardupilotmega")
mavutil.mavlink20 = True

T = TypeVar("T")


class _Logger:
    def __init__(self, logger: Optional[logging.Logger] = None, name: Optional[str] = None):
        if logger is not None:
            self._logger = logger
        else:
            self._logger = logging.getLogger(name or __name__)

    def event(self, msg, *args, **kwargs):
        if hasattr(self._logger, "event"):
            self._logger.event(msg, *args, **kwargs)
        else:
            self._logger.info(msg, *args, **kwargs)

    def __getattr__(self, item):
        return getattr(self._logger, item)


def cpu_info_string():
    try:
        return f"Process ID={os.getpid()} Thread ID={threading.get_native_id()} Core={psutil.Process().cpu_num()}"
    except:
        return "cant load process ID"


def _drain_queue(q: "queue.Queue[T]") -> List[T]:
    out: List[T] = []
    while True:
        try:
            out.append(q.get_nowait())
        except queue.Empty:
            return out


def _push_queue(q, item):
    try:
        q.put_nowait(item)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            pass
        q.put_nowait(item)


class CommunicationEndpoint:
    def __init__(self, config: dict, logger: logging.Logger | None = None):
        self._logger = _Logger(logger, __name__)
        self._node_id = config.get("node_id", 1)
        self._signal_queue = queue.Queue(config.get("signal_queue_max", 100))
        self._telemetry_queue = queue.Queue(config.get("telemetry_queue_max", 100))
        self._link = mavutil.mavlink_connection(config.get("connection_string"))
        self._stop_flag = threading.Event()
        self._thread = None
        self._sleep_time = config.get("command_thread_sleep_time", 0.01)

        self._logger.event(
            f'communication endpoint initialized on {config.get("connection_string")} with node ID: {self._node_id}.'
        )

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop_flag.clear()
        self._thread = threading.Thread(target=self._listen_loop, daemon=True)
        self._thread.start()
        self._logger.event('communication endpoint started.')

    def stop(self) -> None:
        self._stop_flag.set()
        if self._thread:
            self._thread.join(timeout=1.0)
            try:
                self._link.close()
            except Exception:
                pass
        self._logger.info('communication endpoint closed.')

    def send_signal(self, signal_message: SignalMessage) -> None:
        try:
            mavlink_message = build_mavlink_message(signal_message)
            self._link.mav.send(mavlink_message)
            self._logger.info(f'Sent signal {signal_message.signal.name} to {signal_message.destination_id}')

        except Exception as e:
            self._logger.error(f'Failed to send signal: {e}')

    def send_telemetry(self, data: Any) -> None:
        try:
            frame = data if isinstance(data, (bytes, bytearray)) else getattr(data, "get_msgbuf", lambda: b"")()
            self._link.write(frame)
        except:
            self._logger.warning('failed to send telemetry')

    def get_signal_messages(self) -> List[SignalMessage]:
        return _drain_queue(self._signal_queue)

    def get_telemetry_messages(self) -> List[bytes]:
        return _drain_queue(self._telemetry_queue)

    def _listen_loop(self) -> None:
        self._logger.event('skypulse communication endpoint on ' + cpu_info_string())

        while not self._stop_flag.is_set():
            try:
                mavlink_message = self._link.recv_match(blocking=True, timeout=0.2)
            except Exception:
                if self._stop_flag.is_set():
                    return
                continue

            if mavlink_message is None:
                continue

            if mavlink_message.get_msgId() == MESSAGE_ID:
                self._logger.info(f'received signal message: {mavlink_message}')

                signal_message = parse_mavlink_message(mavlink_message)
                if signal_message is None:
                    continue

                if signal_message.destination_id not in (0, self._node_id):
                    continue

                if signal_message.version != VERSION:
                    self._logger.warning(
                        f'version mismatch! local version is {VERSION}, other endpoint is {signal_message.version}'
                    )

                _push_queue(self._signal_queue, signal_message)

            else:
                _push_queue(self._telemetry_queue, mavlink_message.get_msgbuf())
            time.sleep(self._sleep_time)
