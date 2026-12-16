#!/usr/bin/env python3
"""ACP V1 client and CLI for Artemis STM32 firmware."""

from __future__ import annotations

import argparse
from collections import deque
import json
import pathlib
import queue
import re
import shlex
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import BinaryIO, Callable, Iterable

try:
    import serial
except ImportError:  # pragma: no cover - exercised by CLI users without pyserial.
    serial = None


MAX_PAYLOAD = 64
CMD_RESP = 0x80
CMD_ACK_REQ = 0x40
CMD_OPCODE_MASK = 0x3F

DEVICE_PI = 0x00
DEVICE_STM32 = 0x01

STATUS_NAMES = {
    0x00: "OK",
    0x01: "BAD_LEN",
    0x02: "BAD_CRC",
    0x03: "UNKNOWN_CMD",
    0x04: "INVALID_PARAM",
    0x05: "BUSY",
    0x06: "NOT_SUPPORTED",
    0x07: "INTERNAL_ERROR",
}

OP_PING = 0x00
OP_GET_VERSION = 0x01
OP_GET_STATUS = 0x02
OP_GET_CAPS = 0x04
OP_AUDIO_ROUTE_SET = 0x10
OP_AUDIO_ROUTE_GET_ACTIVE = 0x11
OP_LED_SET = 0x12
OP_CTRL_SET = 0x13
OP_CTRL_GET = 0x14
OP_AUDIO_ROUTE_PREPARE = 0x15
OP_AUDIO_ROUTE_COMMIT = 0x16
OP_VIRTUAL_ROUTE_SET = 0x17
OP_VIRTUAL_ROUTE_GET = 0x18
OP_VIRTUAL_ROUTE_PREPARE = 0x19
OP_PRESET_SETTINGS_SET = 0x1A
OP_PRESET_SETTINGS_GET = 0x1B
OP_MIXER_SET = 0x20
OP_MIXER_GET = 0x21
OP_TEXT_EXEC = 0x2E
OP_TEXT_READ = 0x2F
LED_WHITE_BALANCE_OP = 0x08
LED_SAVE_OP = 0x0A
LED_BRIGHTNESS_OP = 0x0B

ROUTE_IOV_DEFAULT = 0x5A
ROUTE_IOV_A_INPUT_SELECT = 0x80
ROUTE_IOV_B_INPUT_SELECT = 0x40
ROUTE_IOV_A_OUTPUT_SELECT = 0x20
ROUTE_IOV_B_OUTPUT_SELECT = 0x10
ROUTE_IOV_OUTPUT_SELECT_MASK = ROUTE_IOV_A_OUTPUT_SELECT | ROUTE_IOV_B_OUTPUT_SELECT
ROUTE_IOV_V1_BYPASS = 0x08
ROUTE_IOV_LEFT_MIX = 0x04
ROUTE_IOV_V2_BYPASS = 0x02
ROUTE_IOV_V0_BYPASS = ROUTE_IOV_V2_BYPASS  # Legacy host API alias.
ROUTE_IOV_RIGHT_MIX = 0x01
ROUTE_SLOT_COUNT = 647
ROUTE_SLOT_BANK_MASK = 0x0C
ROUTE_MISC_GLOBAL_MUTE = 0x01
ROUTE_MISC_BUS_B_PHASE_INVERT = 0x02
ROUTE_MISC_LOOP6_ACTIVE = 0x10
ROUTE_MISC_LOOP7_ACTIVE = 0x20
ROUTE_MISC_L1_PHYSICAL_BYPASS = 0x40
ROUTE_MISC_L2_PHYSICAL_BYPASS = 0x80
ROUTE_CONTROL_MISC_MASK = (
    ROUTE_MISC_GLOBAL_MUTE
    | ROUTE_MISC_BUS_B_PHASE_INVERT
    | ROUTE_MISC_LOOP6_ACTIVE
    | ROUTE_MISC_LOOP7_ACTIVE
    | ROUTE_MISC_L1_PHYSICAL_BYPASS
    | ROUTE_MISC_L2_PHYSICAL_BYPASS
)
FEATURE_PAIRED_VIRTUAL_LOOPS = 0x0040
FEATURE_CTRL_RELAYS = 0x0080
FEATURE_AUDIO_ROUTE_PREPARE_COMMIT = 0x0100
FEATURE_VIRTUAL_PLACEMENT = 0x0200
FEATURE_PRESET_SETTINGS = 0x0400
PRESET_INPUT_BUFFERS_DISABLED = 0x01
PRESET_VALID_MASK = PRESET_INPUT_BUFFERS_DISABLED

CTRL_1_CLOSED = 0x01
CTRL_2_CLOSED = 0x02
CTRL_VALID_MASK = CTRL_1_CLOSED | CTRL_2_CLOSED

ROUTE_OUTPUT_SOURCES = ("BUSA", "BUSB", "MIX")
FOOTSWITCH_EVENT_RE = re.compile(r"^FSW([1-5])\s+(PRESS|RELEASE)$")
EXPRESSION_EVENT_RE = re.compile(r"^EXP([12])\s+(\d{1,3})$")
MIDI_RX_PREFIX = "MIDI RX "
MIDI_FIELD_RE = re.compile(r"\b([A-Za-z][A-Za-z0-9_]*)=([^\s]+)")
MIDI_NOTE_VALUE_RE = re.compile(r"^(\d+)\(([^()]*)\)$")
SERIAL_TEXT_LINE_MAX = 256

MIDI_RECEIVE_MODE_ALIASES = {
    "off": ("off", "OFF"),
    "none": ("off", "OFF"),
    "no-receive": ("off", "OFF"),
    "no-recieve": ("off", "OFF"),
    "not-receive": ("off", "OFF"),
    "not-recieve": ("off", "OFF"),
    "receive": ("receive", "ON"),
    "recieve": ("receive", "ON"),
    "recv": ("receive", "ON"),
    "pure": ("receive", "ON"),
    "pure-receive": ("receive", "ON"),
    "pure-recieve": ("receive", "ON"),
    "on": ("receive", "ON"),
    "decode": ("receive", "ON"),
    "passthrough": ("passthrough", "THRU"),
    "pass-through": ("passthrough", "THRU"),
    "pass_through": ("passthrough", "THRU"),
    "thru": ("passthrough", "THRU"),
    "raw": ("passthrough", "RAW"),
    "all": ("all", "ALL"),
}


class VirtualPosition(IntEnum):
    """Rev-E codec V1/channel 0 and V2/channel 1 insertion sites.

    MID is after physical position 2 on A, position 1 on B (including bypassed
    positions). POST is before BUS_SWAP. At a shared site V1 precedes V2.
    """

    OFF = 0
    A_PRE = 1
    A_MID = 2
    A_POST = 3
    B_PRE = 4
    B_MID = 5
    B_POST = 6


def virtual_position(value: VirtualPosition | int | str) -> VirtualPosition:
    if isinstance(value, str):
        try:
            return VirtualPosition[value.upper().replace("-", "_")]
        except KeyError:
            raise ValueError(f"invalid virtual position: {value!r}") from None
    if not isinstance(value, int) or isinstance(value, bool):
        raise ValueError("virtual position must be a named position or integer 0..6")
    try:
        return VirtualPosition(value)
    except ValueError:
        raise ValueError("virtual position must be in the range 0..6") from None


def decode_virtual_positions(data: bytes) -> tuple[VirtualPosition, VirtualPosition]:
    if len(data) != 2:
        raise AcpError("unexpected virtual route response length")
    try:
        return VirtualPosition(data[0]), VirtualPosition(data[1])
    except ValueError:
        raise AcpError("invalid virtual position in response") from None


@dataclass(frozen=True)
class Packet:
    cmd: int
    payload: bytes


@dataclass(frozen=True)
class MixerSetCommand:
    bus: str = "both"
    attenuation_db: float | None = None
    mute: bool | None = None


@dataclass(frozen=True)
class TextResult:
    output: str
    raw: bytes
    output_id: int
    total_len: int
    truncated: bool


@dataclass(frozen=True)
class FootswitchEvent:
    switch: int
    action: str
    pressed: bool
    line: str
    timestamp: float

    @property
    def name(self) -> str:
        return f"FSW{self.switch}"

    def __str__(self) -> str:
        return self.line


@dataclass(frozen=True)
class ExpressionEvent:
    pedal: int
    value: int
    line: str
    timestamp: float

    @property
    def name(self) -> str:
        return f"EXP{self.pedal}"

    def __str__(self) -> str:
        return self.line


@dataclass(frozen=True)
class MidiEvent:
    kind: str
    line: str
    timestamp: float
    fields: dict[str, int | str]
    data: tuple[int, ...] = ()

    @property
    def channel(self) -> int | None:
        value = self.fields.get("ch")
        return value if isinstance(value, int) else None

    @property
    def status(self) -> int | None:
        value = self.fields.get("status")
        if isinstance(value, int):
            return value
        if self.data and self.data[0] >= 0x80:
            return self.data[0]
        return None

    def __str__(self) -> str:
        return self.line


@dataclass
class _CallbackDelivery:
    kind: str
    value: object
    latest_key: tuple[object, ...] | None = None


class AcpError(RuntimeError):
    pass


class AcpTimeout(AcpError):
    pass


class AcpStatusError(AcpError):
    def __init__(self, status: int, data: bytes = b""):
        self.status = status
        self.data = data
        super().__init__(f"ACP status {status_name(status)}")


def status_name(status: int) -> str:
    return STATUS_NAMES.get(status, f"0x{status:02X}")


def parse_int(text: str) -> int:
    return int(text, 0)


def parse_footswitch_event_line(line: str, timestamp: float | None = None) -> FootswitchEvent | None:
    text = line.strip()
    match = FOOTSWITCH_EVENT_RE.match(text)
    if match is None:
        return None

    switch = int(match.group(1))
    action = match.group(2)
    return FootswitchEvent(
        switch=switch,
        action=action,
        pressed=(action == "PRESS"),
        line=f"FSW{switch} {action}",
        timestamp=time.monotonic() if timestamp is None else timestamp,
    )


def parse_expression_event_line(line: str, timestamp: float | None = None) -> ExpressionEvent | None:
    text = line.strip()
    match = EXPRESSION_EVENT_RE.match(text)
    if match is None:
        return None

    pedal = int(match.group(1))
    value = int(match.group(2))
    if not 0 <= value <= 127:
        return None

    return ExpressionEvent(
        pedal=pedal,
        value=value,
        line=f"EXP{pedal} {value}",
        timestamp=time.monotonic() if timestamp is None else timestamp,
    )


def normalize_midi_receive_mode(mode: str) -> tuple[str, str]:
    key = mode.strip().lower().replace("_", "-").replace(" ", "-")
    try:
        return MIDI_RECEIVE_MODE_ALIASES[key]
    except KeyError as exc:
        choices = ", ".join(("off", "receive", "passthrough"))
        raise ValueError(f"MIDI receive mode must be one of: {choices}") from exc


def _parse_midi_scalar(raw: str) -> int | str:
    text = raw.rstrip(",")
    try:
        return int(text, 0)
    except ValueError:
        return text


def _parse_midi_data_bytes(text: str, *, default_base: int = 16) -> tuple[int, ...]:
    data: list[int] = []
    for token in text.split():
        clean = token.strip().rstrip(",")
        if not clean or clean == "(none)":
            continue
        try:
            value = int(clean, 0 if clean.lower().startswith("0x") else default_base)
        except ValueError:
            break
        if not 0 <= value <= 0xFF:
            break
        data.append(value)
    return tuple(data)


def _midi_fields(body: str) -> dict[str, int | str]:
    fields: dict[str, int | str] = {}
    for match in MIDI_FIELD_RE.finditer(body):
        key = match.group(1)
        raw = match.group(2).rstrip(",")
        if key == "note":
            note_match = MIDI_NOTE_VALUE_RE.match(raw)
            if note_match is not None:
                fields["note"] = int(note_match.group(1))
                fields["note_name"] = note_match.group(2)
                continue
        fields[key] = _parse_midi_scalar(raw)
    return fields


def _channel_status(base: int, fields: dict[str, int | str]) -> int | None:
    channel = fields.get("ch")
    if not isinstance(channel, int) or not 1 <= channel <= 16:
        return None
    return base | ((channel - 1) & 0x0F)


def _midi_event_data(kind: str, fields: dict[str, int | str], body: str) -> tuple[int, ...]:
    if kind == "RAW":
        return _parse_midi_data_bytes(body[len("RAW") :].strip(), default_base=0)

    realtime_status = {
        "Clock": 0xF8,
        "Start": 0xFA,
        "Continue": 0xFB,
        "Stop": 0xFC,
        "ActiveSense": 0xFE,
        "Reset": 0xFF,
    }.get(kind)
    if realtime_status is not None:
        return (realtime_status,)

    if kind == "SysEx":
        if "start" in body:
            return (0xF0,)
        if "end" in body or "EOX" in body:
            return (0xF7,)
        value = fields.get("data")
        return (value,) if isinstance(value, int) and 0 <= value <= 0x7F else ()

    if kind == "EOX":
        return (0xF7,)

    if kind == "stray":
        value = fields.get("data")
        return (value,) if isinstance(value, int) and 0 <= value <= 0x7F else ()

    status = fields.get("status")
    if isinstance(status, int):
        marker = " data="
        data = ()
        if marker in body:
            data = _parse_midi_data_bytes(body.split(marker, 1)[1])
        return (status, *data)

    if kind in {"NoteOn", "NoteOff"}:
        status_value = _channel_status(0x90 if kind == "NoteOn" else 0x80, fields)
        note = fields.get("note")
        velocity = fields.get("vel")
        if status_value is not None and isinstance(note, int) and isinstance(velocity, int):
            return (status_value, note, velocity)
    elif kind == "PolyPressure":
        status_value = _channel_status(0xA0, fields)
        note = fields.get("note")
        pressure = fields.get("pressure")
        if status_value is not None and isinstance(note, int) and isinstance(pressure, int):
            return (status_value, note, pressure)
    elif kind == "CC":
        status_value = _channel_status(0xB0, fields)
        controller = fields.get("cc")
        value = fields.get("value")
        if status_value is not None and isinstance(controller, int) and isinstance(value, int):
            return (status_value, controller, value)
    elif kind == "ProgramChange":
        status_value = _channel_status(0xC0, fields)
        program = fields.get("program")
        if status_value is not None and isinstance(program, int):
            return (status_value, program)
    elif kind == "ChannelPressure":
        status_value = _channel_status(0xD0, fields)
        pressure = fields.get("pressure")
        if status_value is not None and isinstance(pressure, int):
            return (status_value, pressure)
    elif kind == "PitchBend":
        status_value = _channel_status(0xE0, fields)
        value = fields.get("value")
        if status_value is not None and isinstance(value, int):
            return (status_value, value & 0x7F, (value >> 7) & 0x7F)
    elif kind == "MTCQuarterFrame":
        value = fields.get("value")
        if isinstance(value, int):
            return (0xF1, value)
    elif kind == "SongPosition":
        value = fields.get("value")
        if isinstance(value, int):
            return (0xF2, value & 0x7F, (value >> 7) & 0x7F)
    elif kind == "SongSelect":
        song = fields.get("song")
        if isinstance(song, int):
            return (0xF3, song)
    elif kind == "TuneRequest":
        return (0xF6,)

    return ()


def parse_midi_event_line(line: str, timestamp: float | None = None) -> MidiEvent | None:
    text = line.strip()
    if not text.startswith(MIDI_RX_PREFIX):
        return None

    body = text[len(MIDI_RX_PREFIX) :].strip()
    if not body:
        return None

    first = body.split(maxsplit=1)[0]
    kind = "System" if first.startswith("status=") else first
    fields = _midi_fields(body)
    return MidiEvent(
        kind=kind,
        line=text,
        timestamp=time.monotonic() if timestamp is None else timestamp,
        fields=fields,
        data=_midi_event_data(kind, fields, body),
    )


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    code_index = 0
    out.append(0)
    code = 1

    for byte in data:
        if byte == 0:
            out[code_index] = code
            code_index = len(out)
            out.append(0)
            code = 1
            continue

        out.append(byte)
        code += 1
        if code == 0xFF:
            out[code_index] = code
            code_index = len(out)
            out.append(0)
            code = 1

    out[code_index] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    index = 0

    while index < len(data):
        code = data[index]
        index += 1
        if code == 0:
            raise ValueError("zero byte inside COBS frame")

        for _ in range(1, code):
            if index >= len(data):
                raise ValueError("short COBS code block")
            out.append(data[index])
            index += 1

        if code != 0xFF and index < len(data):
            out.append(0)

    return bytes(out)


def encode_frame(cmd: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too large: {len(payload)} > {MAX_PAYLOAD}")

    core = bytes([cmd & 0xFF, len(payload)]) + payload
    crc = crc16_ccitt_false(core)
    core += bytes([crc & 0xFF, crc >> 8])
    return b"\x00" + cobs_encode(core) + b"\x00"


def decode_encoded_frame(encoded: bytes) -> Packet:
    core = cobs_decode(encoded)
    if len(core) < 4:
        raise ValueError("core packet too short")

    cmd = core[0]
    payload_len = core[1]
    expected_len = 1 + 1 + payload_len + 2
    if payload_len > MAX_PAYLOAD or len(core) != expected_len:
        raise ValueError("core packet length mismatch")

    expected_crc = core[-2] | (core[-1] << 8)
    actual_crc = crc16_ccitt_false(core[:-2])
    if expected_crc != actual_crc:
        raise ValueError("CRC mismatch")

    return Packet(cmd=cmd, payload=core[2:-2])


def decode_frame(frame: bytes) -> Packet:
    if len(frame) < 3 or frame[0] != 0 or frame[-1] != 0:
        raise ValueError("ACP frame must include leading and trailing delimiters")
    return decode_encoded_frame(frame[1:-1])


def le_u16(data: bytes, offset: int) -> int:
    return data[offset] | (data[offset + 1] << 8)


def u16_bytes(value: int) -> bytes:
    return bytes([value & 0xFF, (value >> 8) & 0xFF])


def encode_mixer_set_data(command: MixerSetCommand) -> bytes:
    bus = command.bus.lower()
    if bus == "a":
        flags = 0x01
    elif bus == "b":
        flags = 0x02
    elif bus == "both":
        flags = 0x03
    else:
        raise ValueError("bus must be a, b, or both")

    atten_cb = 0
    if command.mute is not None:
        flags |= 0x04
        if command.mute:
            flags |= 0x08
    if command.attenuation_db is not None:
        atten_cb = round(max(0.0, min(78.0, command.attenuation_db)) * 100)
        flags |= 0x10
    if command.mute is None and command.attenuation_db is None:
        raise ValueError("mixer command needs attenuation_db or mute")

    return bytes([flags]) + u16_bytes(atten_cb)


def upper_choice(text: str) -> str:
    return text.upper()


def midi_mode_arg(text: str) -> str:
    key = text.strip().lower().replace("_", "-").replace(" ", "-")
    if key == "status":
        return key
    try:
        normalize_midi_receive_mode(key)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc
    return key


def route_iov_output_sources(route_iov: int) -> tuple[str, str]:
    base = route_iov & ROUTE_IOV_OUTPUT_SELECT_MASK
    if base == ROUTE_IOV_B_OUTPUT_SELECT:
        left, right = "BUSA", "BUSB"
    elif base == ROUTE_IOV_A_OUTPUT_SELECT:
        left, right = "BUSB", "BUSA"
    else:
        raise ValueError("IOV output bits must select BUSA/BUSB or BUSB/BUSA")

    if route_iov & ROUTE_IOV_LEFT_MIX:
        left = "MIX"
    if route_iov & ROUTE_IOV_RIGHT_MIX:
        right = "MIX"
    return left, right


def route_iov_with_inputs(route_iov: int, input_a: str | None, input_b: str | None) -> int:
    if input_a is not None:
        route_iov = (route_iov | ROUTE_IOV_A_INPUT_SELECT) if input_a == "B" else (route_iov & ~ROUTE_IOV_A_INPUT_SELECT)
    if input_b is not None:
        route_iov = (route_iov | ROUTE_IOV_B_INPUT_SELECT) if input_b == "B" else (route_iov & ~ROUTE_IOV_B_INPUT_SELECT)
    return route_iov


def route_iov_with_outputs(route_iov: int, left: str | None, right: str | None) -> int:
    current_left, current_right = route_iov_output_sources(route_iov)
    left = current_left if left is None else left
    right = current_right if right is None else right

    if left == "MIX" and right == "MIX":
        base = route_iov & ROUTE_IOV_OUTPUT_SELECT_MASK
        if base not in (ROUTE_IOV_B_OUTPUT_SELECT, ROUTE_IOV_A_OUTPUT_SELECT):
            base = ROUTE_IOV_B_OUTPUT_SELECT
    elif left == "MIX":
        if right == "BUSA":
            base = ROUTE_IOV_A_OUTPUT_SELECT
        elif right == "BUSB":
            base = ROUTE_IOV_B_OUTPUT_SELECT
        else:
            raise ValueError("right output must be BUSA, BUSB, or MIX")
    elif right == "MIX":
        if left == "BUSA":
            base = ROUTE_IOV_B_OUTPUT_SELECT
        elif left == "BUSB":
            base = ROUTE_IOV_A_OUTPUT_SELECT
        else:
            raise ValueError("left output must be BUSA, BUSB, or MIX")
    elif (left, right) == ("BUSA", "BUSB"):
        base = ROUTE_IOV_B_OUTPUT_SELECT
    elif (left, right) == ("BUSB", "BUSA"):
        base = ROUTE_IOV_A_OUTPUT_SELECT
    else:
        raise ValueError("outputs cannot route the same physical bus to both jacks")

    mix_bits = (ROUTE_IOV_LEFT_MIX if left == "MIX" else 0) | (ROUTE_IOV_RIGHT_MIX if right == "MIX" else 0)
    route_iov &= ~(ROUTE_IOV_OUTPUT_SELECT_MASK | ROUTE_IOV_LEFT_MIX | ROUTE_IOV_RIGHT_MIX)
    return route_iov | base | mix_bits


def route_iov_with_virtual_bypasses(
    route_iov: int,
    *,
    v1_bypass: bool | None = None,
    v2_bypass: bool | None = None,
    v0_bypass: bool | None = None,
) -> int:
    if v2_bypass is not None and v0_bypass is not None and bool(v2_bypass) != bool(v0_bypass):
        raise ValueError("v2_bypass conflicts with legacy v0_bypass")
    resolved_v2_bypass = v2_bypass if v2_bypass is not None else v0_bypass
    if resolved_v2_bypass is not None:
        route_iov = (
            (route_iov | ROUTE_IOV_V2_BYPASS)
            if resolved_v2_bypass
            else (route_iov & ~ROUTE_IOV_V2_BYPASS)
        )
    if v1_bypass is not None:
        route_iov = (route_iov | ROUTE_IOV_V1_BYPASS) if v1_bypass else (route_iov & ~ROUTE_IOV_V1_BYPASS)
    return route_iov


def build_route_iov(
    base_iov: int | None,
    *,
    input_a: str | None = None,
    input_b: str | None = None,
    left: str | None = None,
    right: str | None = None,
    v1_bypass: bool | None = None,
    v2_bypass: bool | None = None,
    v0_bypass: bool | None = None,
) -> int:
    route_iov = ROUTE_IOV_DEFAULT if base_iov is None else (base_iov & 0xFF)
    route_iov = route_iov_with_inputs(route_iov, input_a, input_b)
    route_iov = route_iov_with_outputs(route_iov, left, right)
    route_iov = route_iov_with_virtual_bypasses(
        route_iov,
        v1_bypass=v1_bypass,
        v2_bypass=v2_bypass,
        v0_bypass=v0_bypass,
    )
    return route_iov & 0xFF


def route_misc_with_paired_physical_bypasses(
    route_misc: int,
    *,
    l1_physical_bypass: bool | None = None,
    l2_physical_bypass: bool | None = None,
) -> int:
    """Overlay L1/L2 physical-bypass flags without changing other misc controls."""
    for bypassed, mask in (
        (l1_physical_bypass, ROUTE_MISC_L1_PHYSICAL_BYPASS),
        (l2_physical_bypass, ROUTE_MISC_L2_PHYSICAL_BYPASS),
    ):
        if bypassed is None:
            continue
        route_misc = (route_misc | mask) if bypassed else (route_misc & ~mask)
    return route_misc & 0xFF


def paired_loop_selector_states(
    *,
    physical_bypass: bool,
    virtual_bypass: bool,
) -> tuple[bool, bool]:
    """Return `(return_select_on, virtual_send_select_on)` for either pair."""
    return not bool(virtual_bypass), bool(physical_bypass) == bool(virtual_bypass)


class AcpClient:
    def __init__(
        self,
        port: str | BinaryIO,
        baud: int = 460800,
        timeout: float = 0.05,
        retries: int = 2,
        event_queue_size: int | None = 256,
        callback_queue_size: int = 256,
        packet_queue_size: int = 64,
    ):
        self.timeout = timeout
        self.retries = retries
        self.seq = 0
        self._owns_serial = isinstance(port, str)
        self._request_lock = threading.Lock()
        self._reader_stop = threading.Event()
        self._reader_thread: threading.Thread | None = None
        self._reader_error: Exception | None = None
        self._packet_queue: queue.Queue[Packet] = queue.Queue(
            maxsize=max(1, int(packet_queue_size))
        )
        self._compat_event_queues_enabled = event_queue_size != 0
        # `None` was historically accepted by some callers; keep accepting it
        # but map it to the bounded default instead of Queue(maxsize=0), which
        # Python defines as unbounded.
        compat_queue_size = 256 if event_queue_size is None else max(1, int(event_queue_size))
        self._footswitch_queue: queue.Queue[FootswitchEvent] = queue.Queue(maxsize=compat_queue_size)
        self._expression_queue: queue.Queue[ExpressionEvent] = queue.Queue(maxsize=compat_queue_size)
        self._midi_queue: queue.Queue[MidiEvent] = queue.Queue(maxsize=compat_queue_size)
        self._line_queue: queue.Queue[str] = queue.Queue(maxsize=compat_queue_size)
        self._footswitch_callbacks: list[Callable[[FootswitchEvent], None]] = []
        self._expression_callbacks: list[Callable[[ExpressionEvent], None]] = []
        self._midi_callbacks: list[Callable[[MidiEvent], None]] = []
        self._line_callbacks: list[Callable[[str], None]] = []
        self._callback_queue_size = max(1, int(callback_queue_size))
        self._event_condition = threading.Condition()
        self._event_pending: deque[_CallbackDelivery] = deque()
        self._event_latest: dict[tuple[str, tuple[object, ...]], _CallbackDelivery] = {}
        self._event_stop = threading.Event()
        self._event_thread: threading.Thread | None = None
        self._event_dropped = 0
        self._event_dropped_footswitch = 0
        self._event_dropped_continuous = 0
        self._event_superseded = 0
        self._compat_event_dropped = 0
        self._packet_queue_dropped = 0

        if isinstance(port, str):
            if serial is None:
                raise AcpError("pyserial is required: python -m pip install pyserial")
            try:
                self.ser = serial.Serial(port, baudrate=baud, timeout=timeout, write_timeout=timeout)
            except Exception as exc:
                raise AcpError(f"could not open serial port {port}: {exc}") from exc
            self._drain_input()
        else:
            self.ser = port

    def close(self) -> None:
        self.stop_event_listener()
        if self._owns_serial:
            self.ser.close()

    def __enter__(self) -> "AcpClient":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def _read_byte(self, deadline: float) -> bytes:
        while time.monotonic() < deadline:
            byte = self.ser.read(1)
            if byte:
                return byte
        raise AcpTimeout("timed out waiting for ACP byte")

    def _drain_input(self) -> None:
        if hasattr(self.ser, "reset_input_buffer"):
            self.ser.reset_input_buffer()

    def _reader_active(self) -> bool:
        return self._reader_thread is not None and self._reader_thread.is_alive()

    def start_event_listener(
        self,
        footswitch_callback: Callable[[FootswitchEvent], None] | None = None,
        *,
        expression_callback: Callable[[ExpressionEvent], None] | None = None,
        midi_callback: Callable[[MidiEvent], None] | None = None,
        line_callback: Callable[[str], None] | None = None,
    ) -> None:
        """Start a background UART reader for ACP packets and text events.

        The listener uses blocking serial reads in one daemon thread. When it is
        active, ACP requests wait on the packet queue populated by that thread,
        so command responses and unsolicited ASCII events cannot race each other
        for bytes from the same UART.
        """

        if footswitch_callback is not None:
            self._footswitch_callbacks.append(footswitch_callback)
        if expression_callback is not None:
            self._expression_callbacks.append(expression_callback)
        if midi_callback is not None:
            self._midi_callbacks.append(midi_callback)
        if line_callback is not None:
            self._line_callbacks.append(line_callback)
        if self._reader_active():
            return

        self._reader_error = None
        self._reader_stop.clear()
        self._start_event_dispatcher()
        self._reader_thread = threading.Thread(target=self._reader_loop, name="artemis-acp-uart-rx", daemon=True)
        self._reader_thread.start()

    def start_footswitch_listener(
        self,
        callback: Callable[[FootswitchEvent], None] | None = None,
        *,
        expression_callback: Callable[[ExpressionEvent], None] | None = None,
        midi_callback: Callable[[MidiEvent], None] | None = None,
        line_callback: Callable[[str], None] | None = None,
    ) -> None:
        self.start_event_listener(
            callback,
            expression_callback=expression_callback,
            midi_callback=midi_callback,
            line_callback=line_callback,
        )

    def start_expression_listener(
        self,
        callback: Callable[[ExpressionEvent], None] | None = None,
        *,
        line_callback: Callable[[str], None] | None = None,
    ) -> None:
        self.start_event_listener(expression_callback=callback, line_callback=line_callback)

    def start_midi_listener(
        self,
        callback: Callable[[MidiEvent], None] | None = None,
        *,
        line_callback: Callable[[str], None] | None = None,
    ) -> None:
        self.start_event_listener(midi_callback=callback, line_callback=line_callback)

    def stop_event_listener(self) -> None:
        thread = self._reader_thread
        self._reader_stop.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=max(0.2, self.timeout + 0.1))
        self._reader_thread = None
        self._event_stop.set()
        with self._event_condition:
            self._event_pending.clear()
            self._event_latest.clear()
            self._event_condition.notify_all()
        event_thread = self._event_thread
        if event_thread is not None and event_thread is not threading.current_thread():
            event_thread.join(timeout=max(0.2, self.timeout + 0.1))
        self._event_thread = None

    def stop_footswitch_listener(self) -> None:
        self.stop_event_listener()

    def get_footswitch_event(self, timeout: float | None = None) -> FootswitchEvent | None:
        if not self._compat_event_queues_enabled:
            return None
        try:
            return self._footswitch_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def get_expression_event(self, timeout: float | None = None) -> ExpressionEvent | None:
        if not self._compat_event_queues_enabled:
            return None
        try:
            return self._expression_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def get_midi_event(self, timeout: float | None = None) -> MidiEvent | None:
        if not self._compat_event_queues_enabled:
            return None
        try:
            return self._midi_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def get_serial_line(self, timeout: float | None = None) -> str | None:
        if not self._compat_event_queues_enabled:
            return None
        try:
            return self._line_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def _clear_packet_queue(self) -> None:
        while True:
            try:
                self._packet_queue.get_nowait()
            except queue.Empty:
                return

    def _put_compat_event(self, target: queue.Queue, value: object) -> None:
        if not self._compat_event_queues_enabled:
            return
        try:
            target.put_nowait(value)
            return
        except queue.Full:
            pass
        dropped = False
        try:
            target.get_nowait()
            dropped = True
        except queue.Empty:
            pass
        try:
            target.put_nowait(value)
        except queue.Full:
            pass
        if dropped:
            with self._event_condition:
                self._compat_event_dropped += 1

    def _put_packet(self, packet: Packet) -> None:
        """Bound stale/unmatched responses while preserving the newest packet."""
        try:
            self._packet_queue.put_nowait(packet)
            return
        except queue.Full:
            pass
        try:
            self._packet_queue.get_nowait()
            self._packet_queue_dropped += 1
        except queue.Empty:
            pass
        try:
            self._packet_queue.put_nowait(packet)
        except queue.Full:
            self._packet_queue_dropped += 1

    def _start_event_dispatcher(self) -> None:
        if self._event_thread is not None and self._event_thread.is_alive():
            return
        self._event_stop = threading.Event()
        self._event_thread = threading.Thread(
            target=self._event_dispatch_loop,
            args=(self._event_stop,),
            name="artemis-acp-event-publisher",
            daemon=True,
        )
        self._event_thread.start()

    def _enqueue_callback_event(
        self,
        kind: str,
        value: object,
        *,
        latest_key: tuple[object, ...] | None = None,
    ) -> None:
        with self._event_condition:
            if self._event_stop.is_set():
                return
            if latest_key is not None:
                queued = self._event_latest.get((kind, latest_key))
                if queued is not None:
                    queued.value = value
                    self._event_superseded += 1
                    self._event_condition.notify()
                    return
            if len(self._event_pending) >= self._callback_queue_size:
                # Footswitch edges are discrete control state. Never evict one
                # merely because expression or MIDI traffic is arriving faster
                # than a subscriber can consume it. Continuous latest-value
                # deliveries are the first eviction candidates; other event
                # kinds may evict each other but cannot evict a footswitch.
                if kind == "footswitch":
                    replacement_index = next(
                        (
                            index
                            for index, queued in enumerate(self._event_pending)
                            if queued.kind != "footswitch" and queued.latest_key is not None
                        ),
                        None,
                    )
                    if replacement_index is None:
                        replacement_index = next(
                            (
                                index
                                for index, queued in enumerate(self._event_pending)
                                if queued.kind != "footswitch"
                            ),
                            0,
                        )
                else:
                    replacement_index = next(
                        (
                            index
                            for index, queued in enumerate(self._event_pending)
                            if queued.kind != "footswitch" and queued.latest_key is not None
                        ),
                        None,
                    )
                    if replacement_index is None and latest_key is None:
                        replacement_index = next(
                            (
                                index
                                for index, queued in enumerate(self._event_pending)
                                if queued.kind != "footswitch"
                            ),
                            None,
                        )
                    if replacement_index is None:
                        self._event_dropped += 1
                        if latest_key is not None:
                            self._event_dropped_continuous += 1
                        return

                dropped = self._event_pending[replacement_index]
                del self._event_pending[replacement_index]
                if dropped.latest_key is not None:
                    self._event_latest.pop((dropped.kind, dropped.latest_key), None)
                self._event_dropped += 1
                if dropped.kind == "footswitch":
                    self._event_dropped_footswitch += 1
                if dropped.latest_key is not None:
                    self._event_dropped_continuous += 1
            delivery = _CallbackDelivery(kind, value, latest_key)
            self._event_pending.append(delivery)
            if latest_key is not None:
                self._event_latest[(kind, latest_key)] = delivery
            self._event_condition.notify()

    def _event_dispatch_loop(self, stop_event: threading.Event) -> None:
        while True:
            with self._event_condition:
                while not self._event_pending and not stop_event.is_set():
                    self._event_condition.wait()
                if stop_event.is_set():
                    return
                delivery = self._event_pending.popleft()
                if delivery.latest_key is not None:
                    self._event_latest.pop((delivery.kind, delivery.latest_key), None)
                kind = delivery.kind
                value = delivery.value
            if kind == "footswitch":
                callbacks = tuple(self._footswitch_callbacks)
            elif kind == "expression":
                callbacks = tuple(self._expression_callbacks)
            elif kind == "midi":
                callbacks = tuple(self._midi_callbacks)
            else:
                callbacks = tuple(self._line_callbacks)
            for callback in callbacks:
                try:
                    callback(value)  # type: ignore[arg-type]
                except Exception:
                    pass

    def event_delivery_status(self) -> dict[str, int | bool]:
        """Return bounded-queue diagnostics without touching the UART."""
        with self._event_condition:
            return {
                "pendingCount": len(self._event_pending),
                "capacity": self._callback_queue_size,
                "dropped": self._event_dropped,
                "droppedFootswitch": self._event_dropped_footswitch,
                "droppedContinuous": self._event_dropped_continuous,
                "superseded": self._event_superseded,
                "latestValueKeys": len(self._event_latest),
                "compatibilityQueuesEnabled": self._compat_event_queues_enabled,
                "compatibilityDropped": self._compat_event_dropped,
                "packetQueuePending": self._packet_queue.qsize(),
                "packetQueueCapacity": self._packet_queue.maxsize,
                "packetQueueDropped": self._packet_queue_dropped,
            }

    def _handle_serial_line(self, raw: bytes) -> None:
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            return

        self._put_compat_event(self._line_queue, line)
        timestamp = time.monotonic()
        footswitch_event = parse_footswitch_event_line(line, timestamp)
        if footswitch_event is not None:
            self._put_compat_event(self._footswitch_queue, footswitch_event)
            if self._footswitch_callbacks:
                self._enqueue_callback_event("footswitch", footswitch_event)

        expression_event = parse_expression_event_line(line, timestamp)
        if expression_event is not None:
            self._put_compat_event(self._expression_queue, expression_event)
            if self._expression_callbacks:
                self._enqueue_callback_event(
                    "expression",
                    expression_event,
                    latest_key=(expression_event.pedal,),
                )

        midi_event = parse_midi_event_line(line, timestamp)
        if midi_event is not None:
            self._put_compat_event(self._midi_queue, midi_event)
            if self._midi_callbacks:
                fields = midi_event.fields
                latest_key: tuple[object, ...] | None = None
                if midi_event.kind == "CC":
                    latest_key = (midi_event.kind, fields.get("ch"), fields.get("cc"))
                elif midi_event.kind in {"ChannelPressure", "PitchBend"}:
                    latest_key = (midi_event.kind, fields.get("ch"))
                elif midi_event.kind == "PolyPressure":
                    latest_key = (midi_event.kind, fields.get("ch"), fields.get("note"))
                self._enqueue_callback_event("midi", midi_event, latest_key=latest_key)

        if self._line_callbacks:
            self._enqueue_callback_event("line", line)

    def _reader_loop(self) -> None:
        in_frame = False
        encoded = bytearray()
        line = bytearray()

        while not self._reader_stop.is_set():
            try:
                # Drain bytes already buffered by the UART in one syscall.
                # Asking for a fixed large block would wait for its timeout on
                # short acknowledgements; when idle still wait for just one
                # byte. The cap bounds work before checking shutdown again.
                waiting = max(0, int(getattr(self.ser, "in_waiting", 0)))
                chunk = self.ser.read(max(1, min(waiting, 256)))
            except Exception as exc:
                if not self._reader_stop.is_set():
                    self._reader_error = exc
                return

            if not chunk:
                self._reader_stop.wait(0.001)
                continue

            for byte in chunk:
                if in_frame:
                    if byte == 0:
                        if not encoded:
                            continue
                        try:
                            self._put_packet(decode_encoded_frame(bytes(encoded)))
                        except ValueError:
                            pass
                        encoded.clear()
                        in_frame = False
                    else:
                        encoded.append(byte)
                    continue

                if byte == 0:
                    line.clear()
                    encoded.clear()
                    in_frame = True
                elif byte in (10, 13):
                    if line:
                        self._handle_serial_line(bytes(line))
                        line.clear()
                elif len(line) < SERIAL_TEXT_LINE_MAX:
                    line.append(byte)
                else:
                    line.clear()

    def _read_packet(self, deadline: float) -> Packet:
        while True:
            if self._read_byte(deadline) == b"\x00":
                break

        encoded = bytearray()
        while True:
            byte = self._read_byte(deadline)
            if byte == b"\x00":
                if not encoded:
                    continue
                return decode_encoded_frame(bytes(encoded))
            encoded.extend(byte)

    def _read_queued_packet(self, deadline: float) -> Packet:
        while time.monotonic() < deadline:
            if self._reader_error is not None and not self._reader_active():
                raise AcpError(f"UART reader stopped: {self._reader_error}") from self._reader_error
            wait = max(0.0, min(0.02, deadline - time.monotonic()))
            try:
                return self._packet_queue.get(timeout=wait)
            except queue.Empty:
                continue
        raise AcpTimeout("timed out waiting for ACP packet")

    def _read_next_packet(self, deadline: float) -> Packet:
        if self._reader_active():
            return self._read_queued_packet(deadline)
        return self._read_packet(deadline)

    def request(self, opcode: int, data: bytes = b"", dest: int = DEVICE_STM32) -> bytes:
        with self._request_lock:
            seq = self._next_seq()
            payload = bytes([dest & 0xFF, seq]) + data
            frame = encode_frame(CMD_ACK_REQ | (opcode & CMD_OPCODE_MASK), payload)
            # The firmware multiplexes ACP with a legacy line-based shell. In
            # practice the shell parser can be left mid-line, which causes some
            # valid ACP frames (notably TEXT_EXEC payloads whose encoded first byte
            # is 0x0D/0x0A) to be consumed as shell text instead of ACP. A leading
            # newline is ignored when the shell is already idle, and otherwise
            # cleanly terminates the stray partial line before the ACP delimiter.
            tx = (b"\n" + frame) if opcode == OP_TEXT_EXEC else frame

            last_error: Exception | None = None
            for _ in range(self.retries + 1):
                if self._reader_active():
                    self._clear_packet_queue()
                else:
                    self._drain_input()
                self.ser.write(tx)
                if hasattr(self.ser, "flush"):
                    self.ser.flush()
                deadline = time.monotonic() + self.timeout

                try:
                    while True:
                        packet = self._read_next_packet(deadline)
                        if (packet.cmd & CMD_RESP) == 0:
                            continue
                        if (packet.cmd & CMD_OPCODE_MASK) != opcode:
                            continue
                        if len(packet.payload) < 3:
                            continue
                        if packet.payload[1] != seq:
                            continue

                        status = packet.payload[2]
                        response_data = packet.payload[3:]
                        if status != 0:
                            raise AcpStatusError(status, response_data)
                        return response_data
                except (AcpTimeout, ValueError, AcpStatusError) as exc:
                    last_error = exc
                    if isinstance(exc, AcpStatusError):
                        raise

            raise AcpTimeout(f"no ACP response after {self.retries + 1} attempts") from last_error

    def ping(self) -> None:
        self.request(OP_PING)

    def get_version(self) -> dict[str, int]:
        data = self.request(OP_GET_VERSION)
        if len(data) != 5:
            raise AcpError("unexpected GET_VERSION length")
        return {
            "proto_major": data[0],
            "proto_minor": data[1],
            "fw_major": data[2],
            "fw_minor": data[3],
            "device_type": data[4],
        }

    def get_caps(self) -> dict[str, int]:
        data = self.request(OP_GET_CAPS)
        if len(data) != 6:
            raise AcpError("unexpected GET_CAPS length")
        return {
            "mtu": data[0],
            "feature_bits": le_u16(data, 1),
            "route_slot_count": le_u16(data, 3),
            "text_chunk_max": data[5],
        }

    def get_status(self) -> dict[str, int]:
        data = self.request(OP_GET_STATUS)
        if len(data) != 7:
            raise AcpError("unexpected GET_STATUS length")
        route_slots, route_misc = decode_route_slot_fields(data[5], data[6])
        return {
            "uart_rx_fill": data[0],
            "uart_rx_drops_sat": data[1],
            "uart_rx_errors_sat": data[2],
            "acp_bad_frames_sat": data[3],
            "route_iov": data[4],
            "route_slots": route_slots,
            "route_misc": route_misc,
        }

    def route_set(
        self,
        route_iov: int,
        route_slots: int,
        route_misc: int,
        *,
        mixer_commands: Iterable[MixerSetCommand] = (),
    ) -> tuple[int, int, int]:
        slot_byte, misc_byte = encode_route_slot_fields(route_slots, route_misc)
        payload = bytes([route_iov & 0xFF, slot_byte, misc_byte])
        payload += b"".join(encode_mixer_set_data(command) for command in mixer_commands)
        data = self.request(
            OP_AUDIO_ROUTE_SET,
            payload,
        )
        if len(data) != 3:
            raise AcpError("unexpected AUDIO_ROUTE_SET length")
        applied_slots, applied_misc = decode_route_slot_fields(data[1], data[2])
        return data[0], applied_slots, applied_misc

    def route_prepare(
        self,
        route_iov: int,
        route_slots: int,
        route_misc: int,
        *,
        mixer_commands: Iterable[MixerSetCommand] = (),
    ) -> tuple[int, int, int, int]:
        """Apply a full route and leave both firmware mute layers engaged.

        The returned guard is required by :meth:`route_commit`. ``route_misc``
        describes the eventual audible state and must therefore have the
        global-mute bit clear.
        """
        if route_slots == 0:
            raise ValueError("AUDIO_ROUTE_PREPARE requires a nonzero full-route slot")
        if route_misc & ROUTE_MISC_GLOBAL_MUTE:
            raise ValueError("AUDIO_ROUTE_PREPARE target must not set global mute")

        slot_byte, misc_byte = encode_route_slot_fields(route_slots, route_misc)
        payload = bytes([route_iov & 0xFF, slot_byte, misc_byte])
        payload += b"".join(encode_mixer_set_data(command) for command in mixer_commands)
        data = self.request(OP_AUDIO_ROUTE_PREPARE, payload)
        if len(data) != 4:
            raise AcpError("unexpected AUDIO_ROUTE_PREPARE length")
        applied_slots, applied_misc = decode_route_slot_fields(data[1], data[2])
        return data[0], applied_slots, applied_misc, data[3]

    def route_commit(self, guard: int) -> tuple[int, int, int, int]:
        """Release a prepared global mute using the LM1972 protected fade."""
        if not 1 <= guard <= 0xFF:
            raise ValueError("route prepare guard must be in the range 1..255")
        data = self.request(OP_AUDIO_ROUTE_COMMIT, bytes([guard]))
        if len(data) != 4:
            raise AcpError("unexpected AUDIO_ROUTE_COMMIT length")
        applied_slots, applied_misc = decode_route_slot_fields(data[1], data[2])
        return data[0], applied_slots, applied_misc, data[3]

    def route_get(self) -> tuple[int, int, int]:
        data = self.request(OP_AUDIO_ROUTE_GET_ACTIVE)
        if len(data) != 3:
            raise AcpError("unexpected AUDIO_ROUTE_GET_ACTIVE length")
        route_slots, route_misc = decode_route_slot_fields(data[1], data[2])
        return data[0], route_slots, route_misc

    def virtual_route_set(
        self, v1: VirtualPosition | int | str, v2: VirtualPosition | int | str,
    ) -> tuple[VirtualPosition, VirtualPosition]:
        """Apply both Rev-E placements with mute/release/settle protection.

        Requires FEATURE_VIRTUAL_PLACEMENT. DSP must already be ready; use
        virtual_route_prepare() and route_commit() to coordinate a DSP update.
        Preserves the current global mute and physical routing.
        """
        payload = bytes([virtual_position(v1), virtual_position(v2)])
        return decode_virtual_positions(self.request(OP_VIRTUAL_ROUTE_SET, payload))

    def virtual_route_get(self) -> tuple[VirtualPosition, VirtualPosition]:
        """Read applied placements (independent of the legacy IOV bypass bits)."""
        return decode_virtual_positions(self.request(OP_VIRTUAL_ROUTE_GET))

    def virtual_route_prepare(
        self, v1: VirtualPosition | int | str, v2: VirtualPosition | int | str,
    ) -> tuple[VirtualPosition, VirtualPosition, int]:
        """Apply/settle placements and hold mute until route_commit(guard).

        Shares the physical route prepare transaction. Each new prepare replaces
        its guard. COMMIT makes the target audible; it is an explicit unmute.
        """
        payload = bytes([virtual_position(v1), virtual_position(v2)])
        data = self.request(OP_VIRTUAL_ROUTE_PREPARE, payload)
        if len(data) != 3 or data[2] == 0:
            raise AcpError("invalid VIRTUAL_ROUTE_PREPARE response")
        return (*decode_virtual_positions(data[:2]), data[2])

    def led_set(self, led_op: int, rgb: tuple[int, int, int] | None = None) -> int:
        payload = bytes([led_op & 0x0F])
        if rgb is not None:
            payload += bytes(value & 0xFF for value in rgb)
        data = self.request(OP_LED_SET, payload)
        if len(data) != 1:
            raise AcpError("unexpected LED_SET length")
        return data[0]

    def led_white_balance(self, r: int, g: int, b: int) -> int:
        return self.led_set(LED_WHITE_BALANCE_OP, (r, g, b))

    def led_save_animation(self) -> int:
        return self.led_set(LED_SAVE_OP)

    def led_brightness(self, brightness: int) -> int:
        brightness = max(0, min(255, brightness))
        data = self.request(OP_LED_SET, bytes([LED_BRIGHTNESS_OP, brightness]))
        if len(data) != 1:
            raise AcpError("unexpected LED_SET length")
        return data[0]

    def preset_settings_set(self, *, input_buffers_disabled: bool | None = None) -> dict[str, bool]:
        """Apply only supplied preset settings; preserve omitted fields."""
        if input_buffers_disabled is not None and not isinstance(input_buffers_disabled, bool):
            raise ValueError("input_buffers_disabled must be a boolean or None")
        mask = PRESET_INPUT_BUFFERS_DISABLED if input_buffers_disabled is not None else 0
        value = PRESET_INPUT_BUFFERS_DISABLED if input_buffers_disabled else 0
        data = self.request(OP_PRESET_SETTINGS_SET, bytes([mask, value]))
        result = decode_preset_settings(data)
        if input_buffers_disabled is not None and result["input_buffers_disabled"] != input_buffers_disabled:
            raise AcpError("PRESET_SETTINGS_SET did not confirm the requested state")
        return result

    def preset_settings_get(self) -> dict[str, bool]:
        return decode_preset_settings(self.request(OP_PRESET_SETTINGS_GET))

    def ctrl_set(self, ctrl1: bool, ctrl2: bool) -> dict[str, bool]:
        state = (CTRL_1_CLOSED if ctrl1 else 0) | (CTRL_2_CLOSED if ctrl2 else 0)
        data = self.request(OP_CTRL_SET, bytes([state]))
        if len(data) != 1:
            raise AcpError("unexpected CTRL_SET length")
        return decode_ctrl_state(data[0])

    def ctrl_get(self) -> dict[str, bool]:
        data = self.request(OP_CTRL_GET)
        if len(data) != 1:
            raise AcpError("unexpected CTRL_GET length")
        return decode_ctrl_state(data[0])

    def mixer_set(
        self,
        bus: str = "both",
        attenuation_db: float | None = None,
        mute: bool | None = None,
    ) -> int:
        command = MixerSetCommand(bus=bus, attenuation_db=attenuation_db, mute=mute)
        payload = encode_mixer_set_data(command)
        data = self.request(OP_MIXER_SET, payload)
        if len(data) != 1:
            raise AcpError("unexpected MIXER_SET length")
        return data[0]

    def mixer_get(self) -> dict[str, float | bool]:
        data = self.request(OP_MIXER_GET)
        if len(data) != 5:
            raise AcpError("unexpected MIXER_GET length")
        flags = data[0]
        return {
            "bus_a_muted": bool(flags & 0x01),
            "bus_b_muted": bool(flags & 0x02),
            "bus_a_atten_db": le_u16(data, 1) / 100.0,
            "bus_b_atten_db": le_u16(data, 3) / 100.0,
        }

    def text_read(self, output_id: int, offset: int) -> tuple[int, int, int, int, bytes]:
        data = self.request(OP_TEXT_READ, bytes([output_id & 0xFF]) + u16_bytes(offset))
        if len(data) < 7:
            raise AcpError("unexpected TEXT_READ length")
        flags = data[0]
        echoed_id = data[1]
        total_len = le_u16(data, 2)
        served_offset = le_u16(data, 4)
        chunk_len = data[6]
        chunk = data[7 : 7 + chunk_len]
        if len(chunk) != chunk_len:
            raise AcpError("short TEXT_READ chunk")
        return flags, echoed_id, total_len, served_offset, chunk

    def text_exec(self, command: str) -> TextResult:
        request = command.encode("ascii", errors="replace")
        data = self.request(OP_TEXT_EXEC, request)
        if len(data) < 5:
            raise AcpError("unexpected TEXT_EXEC length")

        flags = data[0]
        output_id = data[1]
        total_len = le_u16(data, 2)
        chunk_len = data[4]
        chunk = data[5 : 5 + chunk_len]
        if len(chunk) != chunk_len:
            raise AcpError("short TEXT_EXEC chunk")

        raw = bytearray(chunk)
        offset = len(raw)
        while flags & 0x02:
            flags, echoed_id, total_len, served_offset, chunk = self.text_read(output_id, offset)
            if echoed_id != output_id:
                raise AcpError("TEXT_READ output id mismatch")
            if served_offset != offset:
                raise AcpError("TEXT_READ offset mismatch")
            raw.extend(chunk)
            offset += len(chunk)

        return TextResult(
            output=bytes(raw).decode("utf-8", errors="replace"),
            raw=bytes(raw),
            output_id=output_id,
            total_len=total_len,
            truncated=bool(flags & 0x01),
        )

    def set_midi_receive_mode(self, mode: str) -> TextResult:
        _, firmware_mode = normalize_midi_receive_mode(mode)
        return self.text_exec(f"MIDI MON {firmware_mode}")

    def get_midi_receive_mode(self) -> TextResult:
        return self.text_exec("MIDI MON")


def default_mapping_path() -> pathlib.Path:
    return project_root() / "DOCS" / "state_codes" / "8bit_code_mapping.json"


def project_root() -> pathlib.Path:
    return pathlib.Path(__file__).resolve().parents[3]


def firmware_help_path() -> pathlib.Path:
    return project_root() / "help.txt"


def scripts_dir() -> pathlib.Path:
    return project_root() / "scripts"


def route_slot_for_state(state: str, mapping_path: pathlib.Path | None = None) -> int:
    normalized = state.strip()
    if len(normalized) != 8 or any(ch not in "012345" for ch in normalized):
        raise ValueError("state code must be eight digits using 0..5")

    path = default_mapping_path() if mapping_path is None else mapping_path
    mapping = json.loads(path.read_text(encoding="ascii"))
    inverse = {value: int(index_bits, 2) + 1 for index_bits, value in mapping.items()}
    try:
        return inverse[normalized]
    except KeyError as exc:
        raise ValueError(f"unknown state code: {state}") from exc


def route_state_for_slot(route_slots: int, mapping_path: pathlib.Path | None = None) -> str:
    """Return the canonical eight-digit anchor state for one concrete slot."""
    if not 1 <= route_slots <= ROUTE_SLOT_COUNT:
        raise ValueError(f"route_slots must be in the range 1..{ROUTE_SLOT_COUNT}")
    path = default_mapping_path() if mapping_path is None else mapping_path
    mapping = json.loads(path.read_text(encoding="ascii"))
    for index_bits, state in mapping.items():
        if int(index_bits, 2) + 1 == route_slots:
            return str(state)
    raise ValueError(f"unknown route slot: {route_slots}")


def canonicalize_absent_paired_anchors(
    route_iov: int,
    route_slots: int,
    route_misc: int,
) -> tuple[int, int]:
    """Make absent L1/L2 anchors report both paired members bypassed.

    Slot zero preserves the firmware's current topology, so its pair flags are
    intentionally left untouched.
    """
    if route_slots == 0:
        return route_iov & 0xFF, route_misc & 0xFF

    state = route_state_for_slot(route_slots)
    if "1" not in state:
        route_iov |= ROUTE_IOV_V1_BYPASS
        route_misc |= ROUTE_MISC_L1_PHYSICAL_BYPASS
    if "2" not in state:
        route_iov |= ROUTE_IOV_V2_BYPASS
        route_misc |= ROUTE_MISC_L2_PHYSICAL_BYPASS
    return route_iov & 0xFF, route_misc & 0xFF


def encode_route_slot_fields(route_slots: int, route_misc: int) -> tuple[int, int]:
    """Pack a logical 10-bit route-slot index into the two route wire fields."""
    if not 0 <= route_slots <= ROUTE_SLOT_COUNT:
        raise ValueError(f"route_slots must be in the range 0..{ROUTE_SLOT_COUNT}")
    if route_misc & ~ROUTE_CONTROL_MISC_MASK:
        raise ValueError(
            "route_misc may only use mute, phase, Loop 6/7 active, and L1/L2 physical-bypass bits"
        )
    return route_slots & 0xFF, route_misc | ((route_slots >> 8) << 2)


def decode_route_slot_fields(route_slots: int, route_misc: int) -> tuple[int, int]:
    """Unpack the logical route-slot index and control-only route misc value."""
    slot_index = (route_slots & 0xFF) | ((route_misc & ROUTE_SLOT_BANK_MASK) << 6)
    if slot_index > ROUTE_SLOT_COUNT:
        raise ValueError(f"decoded route_slots exceeds {ROUTE_SLOT_COUNT}")
    return slot_index, route_misc & ROUTE_CONTROL_MISC_MASK


def resolve_route_slots(
    *,
    slots: int | None,
    state: str | None,
    full_route: bool,
) -> int:
    """Resolve CLI route-slot inputs without changing legacy slot-0 semantics."""
    if state:
        resolved = route_slot_for_state(state)
    elif full_route:
        resolved = 1 if slots is None else slots
        if resolved == 0:
            raise ValueError("--full-route requires a nonzero --slots value or --state")
    else:
        resolved = 0 if slots is None else slots

    if full_route and resolved == 0:
        raise ValueError("--full-route requires a nonzero --slots value or --state")
    if not 0 <= resolved <= ROUTE_SLOT_COUNT:
        raise ValueError(f"route_slots must be in the range 0..{ROUTE_SLOT_COUNT}")
    return resolved


def print_dict(data: dict[str, object]) -> None:
    for key, value in data.items():
        print(f"{key}: {value}")


def decode_preset_settings(data: bytes) -> dict[str, bool]:
    if len(data) != 1 or data[0] & ~PRESET_VALID_MASK:
        raise AcpError("invalid PRESET_SETTINGS response")
    return {"input_buffers_disabled": bool(data[0] & PRESET_INPUT_BUFFERS_DISABLED)}


def decode_ctrl_state(state: int) -> dict[str, bool]:
    if state & ~CTRL_VALID_MASK:
        raise AcpError(f"invalid CTRL state 0x{state:02X}")
    return {
        "ctrl1_closed": bool(state & CTRL_1_CLOSED),
        "ctrl2_closed": bool(state & CTRL_2_CLOSED),
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Talk to Artemis firmware over ACP")
    parser.add_argument("--port", default="/dev/serial0", help="Serial port, default /dev/serial0")
    parser.add_argument("--baud", type=int, default=460800, help="UART baud, default 460800")
    parser.add_argument("--timeout", type=float, default=0.05, help="ACP response timeout seconds")
    parser.add_argument("--retries", type=int, default=2, help="ACP retries after timeout")

    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("ping")
    sub.add_parser("version")
    sub.add_parser("caps")
    sub.add_parser("status")
    sub.add_parser("route-get")
    sub.add_parser("virtual-get", help="Read Rev-E V1/V2 insertion positions")
    virtual = sub.add_parser(
        "virtual-route", aliases=["virtual-prepare"],
        help="Set Rev-E placements, or hold mute with virtual-prepare",
    )
    virtual.add_argument("v1", type=upper_choice, choices=tuple(VirtualPosition.__members__))
    virtual.add_argument("v2", type=upper_choice, choices=tuple(VirtualPosition.__members__))

    route = sub.add_parser(
        "route",
        aliases=["route-prepare"],
        help="Send AUDIO_ROUTE_SET (or protected AUDIO_ROUTE_PREPARE via route-prepare)",
    )
    route.add_argument("--iov", type=parse_int, help="raw route_iov byte, default 0x5A")
    route.add_argument("--slots", type=parse_int, help="logical route-slot index; 0 preserves the current topology")
    route.add_argument("--state", help="eight-digit state code; overrides --slots")
    route.add_argument(
        "--full-route",
        action="store_true",
        help="send a deterministic full route; defaults to all-bypassed slot 1",
    )
    route.add_argument("--misc", type=parse_int, default=0, help="route_misc base byte")
    route.add_argument("--mute", action="store_true", help="set global mute bit")
    route.add_argument("--phase", action="store_true", help="set Bus B phase-invert bit")
    loop6_group = route.add_mutually_exclusive_group()
    loop6_group.add_argument("--loop6-active", action="store_true", help="activate Loop 6 via route_misc")
    loop6_group.add_argument("--loop6-bypass", action="store_true", help="bypass Loop 6 via route_misc")
    loop7_group = route.add_mutually_exclusive_group()
    loop7_group.add_argument("--loop7-active", action="store_true", help="activate Loop 7 via route_misc")
    loop7_group.add_argument("--loop7-bypass", action="store_true", help="bypass Loop 7 via route_misc")
    l1_physical_group = route.add_mutually_exclusive_group()
    l1_physical_group.add_argument(
        "--l1-physical-bypass",
        action="store_true",
        help="bypass physical L1 while retaining its route anchor",
    )
    l1_physical_group.add_argument(
        "--l1-physical-active",
        action="store_true",
        help="activate physical L1 at its route anchor",
    )
    l2_physical_group = route.add_mutually_exclusive_group()
    l2_physical_group.add_argument(
        "--l2-physical-bypass",
        action="store_true",
        help="bypass physical L2 while retaining its route anchor",
    )
    l2_physical_group.add_argument(
        "--l2-physical-active",
        action="store_true",
        help="activate physical L2 at its route anchor",
    )
    route.add_argument("--input-a", type=upper_choice, choices=("A", "B"), help="Bus A input source")
    route.add_argument("--input-b", type=upper_choice, choices=("A", "B"), help="Bus B input source")
    route.add_argument("--left", "--output-left", dest="left", type=upper_choice, choices=ROUTE_OUTPUT_SOURCES, help="left output source")
    route.add_argument("--right", "--output-right", dest="right", type=upper_choice, choices=ROUTE_OUTPUT_SOURCES, help="right output source")
    v2_group = route.add_mutually_exclusive_group()
    v2_group.add_argument(
        "--v2-bypass",
        "--v0-bypass",
        dest="v2_bypass",
        action="store_true",
        help="bypass VL2 (--v0-bypass is a legacy alias)",
    )
    v2_group.add_argument(
        "--v2-active",
        "--v0-active",
        dest="v2_active",
        action="store_true",
        help="activate VL2 with the L2 route anchor (--v0-active is a legacy alias)",
    )
    v1_group = route.add_mutually_exclusive_group()
    v1_group.add_argument("--v1-bypass", action="store_true", help="bypass VL1")
    v1_group.add_argument("--v1-active", action="store_true", help="activate VL1 with the L1 route anchor")

    route_commit = sub.add_parser(
        "route-commit",
        help="Release a protected AUDIO_ROUTE_PREPARE guard without reapplying relays",
    )
    route_commit.add_argument("guard", type=parse_int, help="guard returned by route-prepare")

    led = sub.add_parser("led", help="Send LED_SET")
    led_sub = led.add_subparsers(dest="led_command", required=True)
    led_sub.add_parser("off")
    led_sub.add_parser("noop")
    led_sub.add_parser("cycle")
    led_sub.add_parser("ramp")
    led_sub.add_parser("chaser")
    led_sub.add_parser("save")
    led_brightness = led_sub.add_parser("brightness", aliases=["bright", "dim"])
    led_brightness.add_argument("brightness", type=int)
    led_set = led_sub.add_parser("set")
    led_set.add_argument("led", type=int, choices=range(1, 6))
    led_set.add_argument("r", type=int)
    led_set.add_argument("g", type=int)
    led_set.add_argument("b", type=int)
    led_balance = led_sub.add_parser("balance", aliases=["wb"])
    led_balance.add_argument("r", type=int)
    led_balance.add_argument("g", type=int)
    led_balance.add_argument("b", type=int)

    ctrl = sub.add_parser("ctrl", help="Control the external footswitch relays")
    ctrl_sub = ctrl.add_subparsers(dest="ctrl_command", required=True)
    ctrl_sub.add_parser("get")
    ctrl_set = ctrl_sub.add_parser("set")
    ctrl_set.add_argument("--ctrl1", choices=("off", "on"), required=True)
    ctrl_set.add_argument("--ctrl2", choices=("off", "on"), required=True)

    mixer = sub.add_parser("mixer")
    mixer_sub = mixer.add_subparsers(dest="mixer_command", required=True)
    mixer_sub.add_parser("get")
    mixer_set = mixer_sub.add_parser("set")
    mixer_set.add_argument("--bus", choices=("a", "b", "both"), default="both")
    mixer_set.add_argument("--atten", type=float)
    mute_group = mixer_set.add_mutually_exclusive_group()
    mute_group.add_argument("--mute", action="store_true")
    mute_group.add_argument("--unmute", action="store_true")

    text = sub.add_parser("text", help="Execute a legacy ASCII command through ACP")
    text.add_argument("text_command", nargs=argparse.REMAINDER)

    midi = sub.add_parser("midi", help="Configure MIDI receive monitoring")
    midi.add_argument(
        "mode",
        nargs="?",
        type=midi_mode_arg,
        default="status",
        metavar="{status,off,receive,passthrough,all}",
        help="status, off, receive/pure, passthrough/raw, or all",
    )

    listen = sub.add_parser("listen", help="Print asynchronous footswitch, expression, and MIDI events from UART")
    listen.add_argument("--all-lines", action="store_true", help="print every UART text line, not only parsed events")
    listen.add_argument("--duration", type=float, help="listen for this many seconds, then exit")
    listen.add_argument("--json", action="store_true", help="print events as JSON objects")
    listen.add_argument(
        "--midi",
        nargs="?",
        const="receive",
        type=midi_mode_arg,
        metavar="{off,receive,passthrough,all}",
        help="set firmware MIDI receive mode before listening; defaults to receive when no value is supplied",
    )

    repl = sub.add_parser("repl", help="Interactive ACP REPL with asynchronous footswitch, expression, and MIDI events")
    repl.add_argument("--no-events", action="store_true", help="disable background event printing")
    repl.add_argument("--all-lines", action="store_true", help="print every UART text line, not only parsed events")
    repl.add_argument("--log", help="append REPL command logs to this file")
    repl.add_argument("--history", help="read/write command history from this file")
    repl.add_argument("--command-gap", type=float, default=0.0, help="delay between script commands")
    return parser


def normalize_argv(argv: list[str] | None) -> list[str]:
    raw = list(sys.argv[1:] if argv is None else argv)
    known_commands = {
        "ping",
        "version",
        "caps",
        "status",
        "route-get",
        "route",
        "route-prepare",
        "route-commit",
        "virtual-route",
        "virtual-prepare",
        "virtual-get",
        "led",
        "ctrl",
        "mixer",
        "midi",
        "text",
        "listen",
        "repl",
    }
    options_with_values = {"--port", "--baud", "--timeout", "--retries"}

    i = 0
    while i < len(raw):
        token = raw[i]
        if token in options_with_values:
            i += 2
            continue
        if any(token.startswith(f"{option}=") for option in options_with_values):
            i += 1
            continue
        if token.startswith("-"):
            i += 1
            continue

        if token not in known_commands:
            raw.insert(i, "text")
            # Legacy firmware shell commands are uppercase by convention.
            # When the user uses the shorthand form like `perm12345`, keep the
            # ACP CLI ergonomic by uppercasing the implicit text command tokens.
            raw[i + 1 :] = [part.upper() for part in raw[i + 1 :]]
        break

    return raw


def dispatch_client_command(args: argparse.Namespace, client: AcpClient) -> int:
    if args.command == "ping":
        client.ping()
        print("OK")
    elif args.command == "version":
        print_dict(client.get_version())
    elif args.command == "caps":
        print_dict(client.get_caps())
    elif args.command == "status":
        print_dict(client.get_status())
    elif args.command == "route-get":
        iov, slots, misc = client.route_get()
        print(f"route_iov=0x{iov:02X} route_slots=0x{slots:02X} route_misc=0x{misc:02X}")
    elif args.command in ("route", "route-prepare"):
        slots = resolve_route_slots(
            slots=args.slots,
            state=args.state,
            full_route=args.full_route or args.command == "route-prepare",
        )
        misc = args.misc
        if args.mute:
            misc |= ROUTE_MISC_GLOBAL_MUTE
        if args.phase:
            misc |= ROUTE_MISC_BUS_B_PHASE_INVERT
        if args.loop6_active:
            misc |= ROUTE_MISC_LOOP6_ACTIVE
        elif args.loop6_bypass:
            misc &= ~ROUTE_MISC_LOOP6_ACTIVE
        if args.loop7_active:
            misc |= ROUTE_MISC_LOOP7_ACTIVE
        elif args.loop7_bypass:
            misc &= ~ROUTE_MISC_LOOP7_ACTIVE
        l1_physical_bypass = (
            True if args.l1_physical_bypass else False if args.l1_physical_active else None
        )
        l2_physical_bypass = (
            True if args.l2_physical_bypass else False if args.l2_physical_active else None
        )
        misc = route_misc_with_paired_physical_bypasses(
            misc,
            l1_physical_bypass=l1_physical_bypass,
            l2_physical_bypass=l2_physical_bypass,
        )
        v2_bypass = True if args.v2_bypass else False if args.v2_active else None
        v1_bypass = True if args.v1_bypass else False if args.v1_active else None
        route_iov = build_route_iov(
            args.iov,
            input_a=args.input_a,
            input_b=args.input_b,
            left=args.left,
            right=args.right,
            v1_bypass=v1_bypass,
            v2_bypass=v2_bypass,
        )
        route_iov, misc = canonicalize_absent_paired_anchors(route_iov, slots, misc)
        if args.command == "route-prepare":
            iov, applied_slots, applied_misc, guard = client.route_prepare(
                route_iov,
                slots,
                misc,
            )
            print(
                f"prepared route_iov=0x{iov:02X} route_slots=0x{applied_slots:02X} "
                f"route_misc=0x{applied_misc:02X} guard=0x{guard:02X}"
            )
        else:
            iov, applied_slots, applied_misc = client.route_set(route_iov, slots, misc)
            print(f"applied route_iov=0x{iov:02X} route_slots=0x{applied_slots:02X} route_misc=0x{applied_misc:02X}")
    elif args.command == "route-commit":
        iov, applied_slots, applied_misc, guard = client.route_commit(args.guard)
        print(
            f"committed route_iov=0x{iov:02X} route_slots=0x{applied_slots:02X} "
            f"route_misc=0x{applied_misc:02X} guard=0x{guard:02X}"
        )
    elif args.command in ("virtual-route", "virtual-prepare", "virtual-get"):
        if args.command == "virtual-prepare":
            v1, v2, guard = client.virtual_route_prepare(args.v1, args.v2)
            print(f"prepared V1={v1.name} V2={v2.name} guard=0x{guard:02X}")
        else:
            v1, v2 = (client.virtual_route_get() if args.command == "virtual-get"
                      else client.virtual_route_set(args.v1, args.v2))
            print(f"applied V1={v1.name} V2={v2.name}")
    elif args.command == "led":
        led_ops = {
            "noop": 0x00,
            "cycle": 0x06,
            "ramp": 0x07,
            "save": LED_SAVE_OP,
            "chaser": 0x0E,
            "off": 0x0F,
        }
        if args.led_command == "set":
            op = client.led_set(args.led, (args.r, args.g, args.b))
        elif args.led_command in ("balance", "wb"):
            op = client.led_white_balance(args.r, args.g, args.b)
        elif args.led_command in ("brightness", "bright", "dim"):
            op = client.led_brightness(args.brightness)
        else:
            op = client.led_set(led_ops[args.led_command])
        print(f"applied led_op=0x{op:X}")
    elif args.command == "ctrl":
        if args.ctrl_command == "get":
            print_dict(client.ctrl_get())
        else:
            state = client.ctrl_set(args.ctrl1 == "on", args.ctrl2 == "on")
            ctrl1 = "ON" if state["ctrl1_closed"] else "OFF"
            ctrl2 = "ON" if state["ctrl2_closed"] else "OFF"
            print(f"applied ctrl1={ctrl1} ctrl2={ctrl2}")
    elif args.command == "mixer":
        if args.mixer_command == "get":
            print_dict(client.mixer_get())
        else:
            mute = True if args.mute else False if args.unmute else None
            flags = client.mixer_set(args.bus, attenuation_db=args.atten, mute=mute)
            print(f"applied mixer_flags=0x{flags:02X}")
    elif args.command == "midi":
        result = client.get_midi_receive_mode() if args.mode == "status" else client.set_midi_receive_mode(args.mode)
        print(result.output, end="")
        if result.truncated:
            print("\nWARN: firmware text output was truncated", file=sys.stderr)
    elif args.command == "text":
        command = " ".join(args.text_command).strip()
        if not command:
            raise ValueError("text command cannot be empty")
        result = client.text_exec(command)
        print(result.output, end="")
        if result.truncated:
            print("\nWARN: firmware text output was truncated", file=sys.stderr)
    else:
        raise ValueError(f"unknown command {args.command}")

    return 0


def event_json(event: FootswitchEvent | ExpressionEvent | MidiEvent) -> str:
    if isinstance(event, FootswitchEvent):
        data: dict[str, object] = {
            "type": "footswitch",
            "switch": event.switch,
            "name": event.name,
            "action": event.action,
            "pressed": event.pressed,
            "timestamp": event.timestamp,
        }
    elif isinstance(event, ExpressionEvent):
        data = {
            "type": "expression",
            "pedal": event.pedal,
            "name": event.name,
            "value": event.value,
            "timestamp": event.timestamp,
        }
    else:
        data = {
            "type": "midi",
            "kind": event.kind,
            "line": event.line,
            "timestamp": event.timestamp,
            "fields": event.fields,
            "bytes": list(event.data),
        }

    return json.dumps(data, separators=(",", ":"))


def run_listen(client: AcpClient, args: argparse.Namespace) -> int:
    if args.midi is not None:
        if args.midi == "status":
            result = client.get_midi_receive_mode()
            print(result.output, end="", file=sys.stderr)
        else:
            client.set_midi_receive_mode(args.midi)

    if args.all_lines:
        def line_callback(line: str) -> None:
            if args.json:
                event = parse_footswitch_event_line(line)
                if event is None:
                    event = parse_expression_event_line(line)
                if event is None:
                    event = parse_midi_event_line(line)
                print(event_json(event) if event is not None else json.dumps({"type": "line", "line": line}), flush=True)
            else:
                print(line, flush=True)

        client.start_event_listener(line_callback=line_callback)
    else:
        def event_callback(event: FootswitchEvent | ExpressionEvent | MidiEvent) -> None:
            print(event_json(event) if args.json else event.line, flush=True)

        client.start_event_listener(
            footswitch_callback=event_callback,
            expression_callback=event_callback,
            midi_callback=event_callback,
        )

    deadline = None if args.duration is None else time.monotonic() + max(0.0, args.duration)
    try:
        while deadline is None or time.monotonic() < deadline:
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    return 0


def log_now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def print_firmware_help_file() -> int:
    path = firmware_help_path()
    if not path.is_file():
        print(f"missing help file: {path}", file=sys.stderr)
        return 1
    print(path.read_text(encoding="utf-8"), end="")
    return 0


def resolve_script_path(script_ref: str) -> pathlib.Path | None:
    candidates: list[pathlib.Path] = []
    ref = pathlib.Path(script_ref)
    if "/" in script_ref:
        candidates.append(ref)
        if ref.suffix != ".acp":
            candidates.append(pathlib.Path(f"{script_ref}.acp"))
    else:
        candidates.extend([ref, scripts_dir() / script_ref])
        if ref.suffix != ".acp":
            candidates.extend([pathlib.Path(f"{script_ref}.acp"), scripts_dir() / f"{script_ref}.acp"])

    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return None


def run_test_args(args: list[str], port: str, baud: int, timeout: float, retries: int) -> int:
    test_dir = pathlib.Path(__file__).resolve().parent / "tests"
    unit_tests = [str(test_dir / name) for name in ("test_artemis_acp.py", "test_virtual_routing.py",
                                                  "test_rev_e_native.py", "test_artemis_flash.py")]
    serial_test = test_dir / "test_artemis_acp_serial.py"
    if not args:
        args = ["unit"]

    if args[0] in {"help", "-h", "--help", "?"}:
        print("Test commands:")
        print("  test unit [pytest args...]    Run non-hardware ACP tests")
        print("  test serial [pytest args...]  Run live UART ACP tests")
        print("  test all [pytest args...]     Run unit and live UART ACP tests")
        print("  test pytest [pytest args...]  Run pytest with your exact args")
        print("")
        print("Serial tests use ACP_PORT/ACP_BAUD as --artemis-port/--artemis-baud.")
        return 0

    mode = args[0]
    extra = args[1:]
    base = [sys.executable, "-m", "pytest"]
    if mode == "unit":
        command = base + [*unit_tests, *extra]
    elif mode == "serial":
        command = base + [
            str(serial_test),
            "--artemis-port",
            port,
            "--artemis-baud",
            str(baud),
            "--artemis-timeout",
            str(timeout),
            "--artemis-retries",
            str(retries),
            *extra,
        ]
    elif mode == "all":
        command = base + [
            *unit_tests,
            str(serial_test),
            "--artemis-port",
            port,
            "--artemis-baud",
            str(baud),
            "--artemis-timeout",
            str(timeout),
            "--artemis-retries",
            str(retries),
            *extra,
        ]
    elif mode == "pytest":
        command = base + extra
    else:
        command = base + [*unit_tests, *args]

    return subprocess.call(command, cwd=test_dir)


def probe_serial(ser: BinaryIO, port: str, baud: int, seconds: float) -> int:
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()
    deadline = time.monotonic() + max(0.0, seconds)
    data = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(256)
        if chunk:
            data.extend(chunk)

    print(f"probe: captured {len(data)} byte(s) from {port} at {baud} baud over {seconds:.2f}s")
    if not data:
        print("probe: no bytes observed")
        return 0

    preview = bytes(data[:256])
    print("probe: hex preview")
    print(preview.hex())
    printable = "".join(chr(b) if 32 <= b < 127 else "." for b in preview)
    print("probe: ascii preview")
    print(printable)
    zero_count = preview.count(0)
    linefeeds = preview.count(10) + preview.count(13)
    print(f"probe: preview contains {zero_count} NUL byte(s) and {linefeeds} CR/LF byte(s)")
    if zero_count > 0:
        print("probe: NUL delimiters suggest ACP framing may be present")
    if linefeeds > 0 and zero_count == 0:
        print("probe: line endings without NUL delimiters suggest plain text/debug UART output")
    return 0


class AcpRepl:
    prompt = "acp> "

    def __init__(
        self,
        port: str,
        baud: int,
        timeout: float,
        retries: int,
        *,
        events: bool,
        all_lines: bool,
        log_path: str | None,
        history_path: str | None,
        command_gap: float,
    ) -> None:
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.retries = retries
        self.events = events
        self.all_lines = all_lines
        self.log_path = pathlib.Path(log_path) if log_path else None
        self.history_path = pathlib.Path(history_path) if history_path else None
        self.command_gap = command_gap
        self.client: AcpClient | None = None
        self._output_lock = threading.Lock()

    def append_log(self, message: str) -> None:
        if self.log_path is None:
            return
        try:
            with self.log_path.open("a", encoding="utf-8") as handle:
                handle.write(f"{log_now()} {message}\n")
        except OSError:
            pass

    def open_client(self) -> AcpClient:
        if self.client is None:
            self.client = AcpClient(self.port, baud=self.baud, timeout=self.timeout, retries=self.retries)
            if self.events:
                if self.all_lines:
                    self.client.start_event_listener(line_callback=self.print_async_line)
                else:
                    self.client.start_event_listener(
                        footswitch_callback=self.print_async_event,
                        expression_callback=self.print_async_expression_event,
                        midi_callback=self.print_async_midi_event,
                    )
        return self.client

    def close_client(self) -> None:
        if self.client is not None:
            self.client.close()
            self.client = None

    def print_async_event(self, event: FootswitchEvent) -> None:
        self.print_async_line(event.line)

    def print_async_expression_event(self, event: ExpressionEvent) -> None:
        self.print_async_line(event.line)

    def print_async_midi_event(self, event: MidiEvent) -> None:
        self.print_async_line(event.line)

    def print_async_line(self, line: str) -> None:
        with self._output_lock:
            if sys.stdin.isatty():
                sys.stdout.write(f"\r\033[K{line}\n{self.prompt}")
                try:
                    import readline

                    sys.stdout.write(readline.get_line_buffer())
                except ImportError:
                    pass
                sys.stdout.flush()
            else:
                print(line, flush=True)

    def run_script(self, script_ref: str) -> int:
        script_path = resolve_script_path(script_ref)
        if script_path is None:
            print(f"acpcli: script not found: {script_ref}", file=sys.stderr)
            return 1
        try:
            script_text = script_path.read_text(encoding="utf-8")
        except OSError:
            print(f"acpcli: script is not readable: {script_path}", file=sys.stderr)
            return 1

        status = 0
        for line in script_text.splitlines():
            stripped = line.lstrip()
            if not stripped or stripped.startswith("#"):
                continue
            status = self.execute_logged_line(stripped)
            if status == 10:
                return 0
            if status != 0:
                return status
            if self.command_gap != 0:
                time.sleep(self.command_gap)
        return status

    def run_probe(self, seconds: float) -> int:
        client = self.open_client()
        was_running = client._reader_active()
        if was_running:
            client.stop_event_listener()
        try:
            return probe_serial(client.ser, self.port, self.baud, seconds)
        finally:
            if was_running:
                client.start_event_listener()

    def run_tests(self, args: list[str]) -> int:
        reopen_after = self.client is not None or self.events
        self.close_client()
        try:
            return run_test_args(args, self.port, self.baud, self.timeout, self.retries)
        finally:
            if reopen_after:
                try:
                    self.open_client()
                except AcpError as exc:
                    print(f"ERROR: {exc}", file=sys.stderr)

    def execute_line(self, line: str) -> int:
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            return 0
        if stripped in {"exit", "quit"}:
            return 10
        if stripped in {"help", "?"}:
            build_parser().print_help()
            return 0
        if stripped in {"HELP", "H", "text HELP", "text H"}:
            return print_firmware_help_file()
        if stripped in {"run help", "run -h", "run --help"}:
            print("Usage: run <script_name_or_path>")
            print("Examples: run reset, run scripts/reset.acp")
            return 0
        if stripped == "run":
            print("Usage: run <script_name_or_path>", file=sys.stderr)
            return 2
        if stripped.startswith("run "):
            return self.run_script(stripped[4:].strip())
        if stripped in {"test help", "tests help"}:
            return run_test_args(["help"], self.port, self.baud, self.timeout, self.retries)
        if stripped in {"test", "tests"}:
            return self.run_tests(["unit"])
        if stripped.startswith("test ") or stripped.startswith("tests "):
            return self.run_tests(shlex.split(stripped, posix=True)[1:])
        if stripped in {"probe help", "probe -h", "probe --help"}:
            print("Usage: probe [seconds]")
            return 0
        if stripped == "probe":
            return self.run_probe(2.0)
        if stripped.startswith("probe "):
            return self.run_probe(float(stripped.split(maxsplit=1)[1]))
        if stripped in {"clear", "cls"}:
            print("\033c", end="")
            return 0

        try:
            command_args = shlex.split(stripped)
        except ValueError as exc:
            print(f"parse error: {exc}", file=sys.stderr)
            return 2

        parser = build_parser()
        try:
            args = parser.parse_args(normalize_argv(command_args))
        except SystemExit as exc:
            return int(exc.code or 0)
        if args.command == "listen":
            if args.midi is not None:
                client = self.open_client()
                if args.midi == "status":
                    result = client.get_midi_receive_mode()
                else:
                    result = client.set_midi_receive_mode(args.midi)
                print(result.output, end="")
            print("async UART events are already handled by this REPL")
            return 0
        if args.command == "repl":
            print("already inside the ACP REPL")
            return 0
        return dispatch_client_command(args, self.open_client())

    def execute_logged_line(self, line: str) -> int:
        self.append_log(
            f"BEGIN command={shlex.quote(line)} port={self.port} baud={self.baud} "
            f"timeout={self.timeout} retries={self.retries} gap={self.command_gap}"
        )
        try:
            status = self.execute_line(line)
        except (AcpError, ValueError) as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            status = 1
        self.append_log(f"END command={shlex.quote(line)} status={status}")
        return status

    def run(self) -> int:
        try:
            import readline
        except ImportError:
            readline = None

        if readline is not None and self.history_path is not None:
            try:
                readline.read_history_file(str(self.history_path))
            except OSError:
                pass

        print("Artemis ACP CLI")
        print(f"Port: {self.port}  Baud: {self.baud}")
        print(f"Timeout: {self.timeout}s  Retries: {self.retries}  Script gap: {self.command_gap}s")
        print("Type ACP commands like: ping, status, route --state 10000000")
        print("Type test help for test commands.")
        print("Type run <script_path> to run an ACP script.")
        print("Type probe [seconds] to sniff raw UART bytes.")
        print("Type help for command help, or exit to quit.")
        if self.log_path is not None:
            print(f"Logging to: {self.log_path}")
        if self.events:
            try:
                self.open_client()
                print("Async UART event listener: on")
            except AcpError as exc:
                print(f"ERROR: {exc}", file=sys.stderr)
        self.append_log(
            f"SESSION start port={self.port} baud={self.baud} timeout={self.timeout} "
            f"retries={self.retries} gap={self.command_gap}"
        )

        try:
            while True:
                try:
                    line = input(self.prompt)
                except EOFError:
                    print()
                    self.append_log("SESSION eof")
                    break
                status = self.execute_logged_line(line)
                if status == 10:
                    break
        finally:
            if readline is not None and self.history_path is not None:
                try:
                    readline.write_history_file(str(self.history_path))
                except OSError:
                    pass
            self.close_client()
            self.append_log("SESSION end")
        return 0


def run_repl(args: argparse.Namespace) -> int:
    return AcpRepl(
        args.port,
        args.baud,
        args.timeout,
        args.retries,
        events=not args.no_events,
        all_lines=args.all_lines,
        log_path=args.log,
        history_path=args.history,
        command_gap=args.command_gap,
    ).run()


def run_cli(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(normalize_argv(argv))

    if args.command == "repl":
        return run_repl(args)

    with AcpClient(args.port, baud=args.baud, timeout=args.timeout, retries=args.retries) as client:
        if args.command == "listen":
            return run_listen(client, args)
        try:
            return dispatch_client_command(args, client)
        except ValueError as exc:
            parser.error(str(exc))

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(run_cli())
    except AcpStatusError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
    except AcpError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
