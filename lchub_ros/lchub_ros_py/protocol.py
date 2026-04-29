from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from typing import Final

from serial import Serial

SERIAL_BAUDRATE: Final[int] = 4_000_000
DEFAULT_SLAVE_ID: Final[int] = 1
STREAM_PAYLOAD_LEN: Final[int] = 44
STREAM_FRAME_LEN: Final[int] = 48
STREAM_TERMINATOR: Final[bytes] = b"\r\n"
MIN_STREAM_FRAME_LEN: Final[int] = STREAM_FRAME_LEN
MAX_STREAM_FRAME_LEN: Final[int] = STREAM_FRAME_LEN
MODBUS_READ_HOLDING_REGISTERS: Final[int] = 0x03
MODBUS_WRITE_SINGLE_REGISTER: Final[int] = 0x06
MODBUS_WRITE_MULTIPLE_REGISTERS: Final[int] = 0x10


@dataclass(frozen=True)
class StreamFrame:
    error_code: int
    count: int
    trigger: bool
    force_raw: tuple[float, float, float, float]
    force: tuple[float, float, float, float]
    force_z_raw: float
    force_z: float
    crc_ok: bool


class ModbusProtocolError(RuntimeError):
    pass


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_rtu_frame(body: bytes) -> bytes:
    return body + struct.pack("<H", crc16_modbus(body))


def parse_stream_frame(frame: bytes) -> StreamFrame:
    if frame[-2:] != STREAM_TERMINATOR:
        raise ValueError("invalid stream terminator")

    if len(frame) != STREAM_FRAME_LEN:
        raise ValueError(f"invalid frame length: expected {STREAM_FRAME_LEN}, got {len(frame)}")

    payload = frame[:STREAM_PAYLOAD_LEN]
    rx_crc = int.from_bytes(frame[STREAM_PAYLOAD_LEN:STREAM_PAYLOAD_LEN + 2], byteorder="little", signed=False)
    crc_ok = rx_crc == crc16_modbus(payload)
    force_raw = struct.unpack_from("<4f", payload, 4)
    force = struct.unpack_from("<4f", payload, 20)
    force_z_raw = struct.unpack_from("<f", payload, 36)[0]
    force_z = struct.unpack_from("<f", payload, 40)[0]

    return StreamFrame(
        error_code=payload[0],
        count=int.from_bytes(payload[1:3], byteorder="little", signed=False),
        trigger=payload[3] != 0,
        force_raw=force_raw,
        force=force,
        force_z_raw=force_z_raw,
        force_z=force_z,
        crc_ok=crc_ok,
    )


class FrameReceiver:
    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes) -> list[StreamFrame]:
        self._buffer.extend(chunk)
        frames: list[StreamFrame] = []
        while True:
            end = self._buffer.find(STREAM_TERMINATOR)
            if end < 0:
                if len(self._buffer) > MAX_STREAM_FRAME_LEN * 10:
                    del self._buffer[:-MAX_STREAM_FRAME_LEN]
                break

            frame_end = end + len(STREAM_TERMINATOR)
            if frame_end < MIN_STREAM_FRAME_LEN:
                del self._buffer[:frame_end]
                break

            frame_start = frame_end - STREAM_FRAME_LEN
            if frame_start < 0:
                del self._buffer[:frame_end]
                continue

            candidate = bytes(self._buffer[frame_start:frame_end])
            parsed_frame: StreamFrame | None = None
            try:
                parsed_frame = parse_stream_frame(candidate)
            except ValueError:
                parsed_frame = None

            del self._buffer[:frame_end]
            if parsed_frame is not None:
                frames.append(parsed_frame)
        return frames


def _scan_modbus_response(
    buffer: bytearray,
    slave_id: int,
    expected_fc: int,
    expected_read_count: int | None,
) -> bytes | None:
    exception_fc = expected_fc | 0x80
    index = 0
    limit = len(buffer) - 4
    while index < limit:
        if buffer[index] != slave_id:
            index += 1
            continue

        function_code = buffer[index + 1]
        if function_code == exception_fc:
            if index + 5 > len(buffer):
                break
            frame = bytes(buffer[index:index + 5])
            body = frame[:-2]
            rx_crc = int.from_bytes(frame[-2:], byteorder="little", signed=False)
            if crc16_modbus(body) != rx_crc:
                index += 1
                continue
            del buffer[:index + 5]
            raise ModbusProtocolError(f"device returned Modbus exception code 0x{frame[2]:02X}")

        if function_code != expected_fc:
            index += 1
            continue

        if expected_fc == MODBUS_READ_HOLDING_REGISTERS:
            if index + 3 > len(buffer):
                break
            byte_count = buffer[index + 2]
            if expected_read_count is not None and byte_count != expected_read_count * 2:
                index += 1
                continue
            frame_len = 3 + byte_count + 2
        else:
            frame_len = 8

        if index + frame_len > len(buffer):
            break

        frame = bytes(buffer[index:index + frame_len])
        body = frame[:-2]
        rx_crc = int.from_bytes(frame[-2:], byteorder="little", signed=False)
        if crc16_modbus(body) != rx_crc:
            index += 1
            continue

        del buffer[:index + frame_len]
        return frame

    if len(buffer) > 16384:
        del buffer[:-512]
    return None


def exchange_modbus_frame(
    serial_port: Serial,
    request: bytes,
    slave_id: int,
    expected_fc: int,
    expected_read_count: int | None,
    timeout_sec: float,
) -> bytes:
    serial_port.reset_output_buffer()
    serial_port.write(request)
    serial_port.flush()

    response_buffer = bytearray()
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        chunk = serial_port.read(4096)
        if chunk:
            response_buffer.extend(chunk)
            frame = _scan_modbus_response(
                response_buffer,
                slave_id=slave_id,
                expected_fc=expected_fc,
                expected_read_count=expected_read_count,
            )
            if frame is not None:
                return frame
        else:
            time.sleep(0.001)

    raise TimeoutError("timed out while waiting for a Modbus response")


def read_holding_registers(
    serial_port: Serial,
    address: int,
    count: int,
    slave_id: int,
    timeout_sec: float,
) -> list[int]:
    if count < 1 or count > 125:
        raise ValueError("count must be in 1..125")

    request = build_rtu_frame(struct.pack(">BBHH", slave_id, MODBUS_READ_HOLDING_REGISTERS, address, count))
    response = exchange_modbus_frame(
        serial_port,
        request=request,
        slave_id=slave_id,
        expected_fc=MODBUS_READ_HOLDING_REGISTERS,
        expected_read_count=count,
        timeout_sec=timeout_sec,
    )
    byte_count = response[2]
    values = struct.unpack(f">{byte_count // 2}H", response[3:3 + byte_count])
    return list(values)


def write_single_register(
    serial_port: Serial,
    address: int,
    value: int,
    slave_id: int,
    timeout_sec: float,
) -> int:
    request = build_rtu_frame(struct.pack(">BBHH", slave_id, MODBUS_WRITE_SINGLE_REGISTER, address, value))
    response = exchange_modbus_frame(
        serial_port,
        request=request,
        slave_id=slave_id,
        expected_fc=MODBUS_WRITE_SINGLE_REGISTER,
        expected_read_count=None,
        timeout_sec=timeout_sec,
    )
    _, _, echoed_address, echoed_value = struct.unpack(">BBHH", response[:-2])
    if echoed_address != address:
        raise ModbusProtocolError("device echoed an unexpected register address")
    return echoed_value


def write_multiple_registers(
    serial_port: Serial,
    address: int,
    values: list[int],
    slave_id: int,
    timeout_sec: float,
) -> int:
    if not values:
        raise ValueError("values must not be empty")
    if len(values) > 123:
        raise ValueError("values length must be <= 123")

    payload = b"".join(struct.pack(">H", value) for value in values)
    request = build_rtu_frame(
        struct.pack(">BBHHB", slave_id, MODBUS_WRITE_MULTIPLE_REGISTERS, address, len(values), len(payload)) + payload
    )
    response = exchange_modbus_frame(
        serial_port,
        request=request,
        slave_id=slave_id,
        expected_fc=MODBUS_WRITE_MULTIPLE_REGISTERS,
        expected_read_count=None,
        timeout_sec=timeout_sec,
    )
    _, _, echoed_address, written_count = struct.unpack(">BBHH", response[:-2])
    if echoed_address != address:
        raise ModbusProtocolError("device echoed an unexpected start address")
    if written_count != len(values):
        raise ModbusProtocolError("device wrote an unexpected register count")
    return written_count
