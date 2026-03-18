import struct
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Optional

from pymavlink.dialects.v20 import ardupilotmega as mavlink

VERSION = 1
MESSAGE_ID = mavlink.MAVLINK_MSG_ID_DATA32
DATA_OFFSET = 0
AUTHENTICATION_OFFSET = 30
AUTHENTICATION_KEY = 0xABCD
MAX_PARAMS = (AUTHENTICATION_OFFSET - 4) // 4  # 6


class Signal(Enum):
    SANITY = 1
    PING = 2
    SNAPSHOT = 3
    TAKEOFF = 4
    LAND = 5
    IDLE = 6
    HALT = 7
    SEEK = 8
    STREAM_ON = 9
    STREAM_OFF = 10
    TELEMETRY_ON = 11
    TELEMETRY_OFF = 12
    SET_TARGET = 13
    SET_TARGET_BY_PIXEL = 14
    INTERCEPT = 15
    INTERCEPT_PIXEL = 16
    ROTATE = 17
    GO_TO = 18


@dataclass(frozen=True, slots=True)
class SignalMessage:
    signal: Signal
    source_id: int = 0
    destination_id: int = 0
    version: int = VERSION
    params: dict[str, Any] = field(default_factory=dict)

    def __getattr__(self, name):
        try:
            return self.params[name]
        except KeyError as e:
            raise AttributeError(f"Unknown param '{name}'") from e


SIGNAL_SCHEMAS = {
    Signal.TAKEOFF: ["height"],
    Signal.SET_TARGET: ["frame_id", "x_center", "y_center", "width", "height"],
    Signal.SET_TARGET_BY_PIXEL: ["frame_id", "x_pixel", "y_pixel"],
    Signal.INTERCEPT_PIXEL: ["frame_id", "x_pixel", "y_pixel"],
    Signal.ROTATE: ["yaw"],
    Signal.GO_TO: ["north", "east", "up"],
}


def build_mavlink_message(signal_message: SignalMessage):
    """Packs SignalMessage into a standard DATA32 message."""
    buffer = bytearray(32)

    struct.pack_into(
        '<BBBB',
        buffer,
        DATA_OFFSET,
        signal_message.version,
        signal_message.source_id,
        signal_message.destination_id,
        int(signal_message.signal.value),
    )
    struct.pack_into('<H', buffer, AUTHENTICATION_OFFSET, AUTHENTICATION_KEY)

    parameter_list = SIGNAL_SCHEMAS.get(signal_message.signal, [])
    if len(parameter_list) > MAX_PARAMS:
        raise ValueError(f"{signal_message.signal} schema too large: {len(parameter_list)} ints; max {MAX_PARAMS}")

    for i, parameter_name in enumerate(parameter_list):
        val = getattr(signal_message, parameter_name)
        offset = 4 + (i * 4)
        struct.pack_into('<i', buffer, offset, int(val))

    return mavlink.MAVLink_data32_message(type=0, len=32, data=list(buffer))


def parse_mavlink_message(mav_msg) -> Optional[SignalMessage]:
    if mav_msg.get_msgId() != mavlink.MAVLINK_MSG_ID_DATA32:
        return None

    raw_data = bytes(mav_msg.data)

    received_key = struct.unpack_from('<H', raw_data, AUTHENTICATION_OFFSET)[0]
    if received_key != AUTHENTICATION_KEY:
        return None

    version, src_id, dest_id, sig_id = struct.unpack_from('<BBBB', raw_data, 0)

    try:
        sig = Signal(sig_id)
    except ValueError:
        return None

    params = {}
    schema = SIGNAL_SCHEMAS.get(sig, [])
    for i, friendly_name in enumerate(schema):
        offset = 4 + (i * 4)
        params[friendly_name] = struct.unpack_from('<i', raw_data, offset)[0]

    return SignalMessage(signal=sig, source_id=src_id, destination_id=dest_id, version=version, params=params)
