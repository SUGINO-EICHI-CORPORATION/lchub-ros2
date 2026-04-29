from __future__ import annotations

import os
import threading
import time
from typing import Final

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from serial import Serial, SerialException

from lchub_ros.msg import Stream
from lchub_ros.srv import ReadHoldingRegisters, WriteMultipleRegisters, WriteSingleRegister

from .protocol import (
    DEFAULT_SLAVE_ID,
    SERIAL_BAUDRATE,
    FrameReceiver,
    StreamFrame,
    read_holding_registers,
    write_multiple_registers,
    write_single_register,
)
from .ranges import RegisterRange, is_span_allowed, parse_register_ranges

DEFAULT_STREAM_TOPIC: Final[str] = "stream"
DEFAULT_POLL_PERIOD_SEC: Final[float] = 0.001
DEFAULT_MODBUS_TIMEOUT_SEC: Final[float] = 0.5
DEFAULT_READ_TIMEOUT_SEC: Final[float] = 0.01
STREAM_DIAGNOSTIC_INTERVAL_SEC: Final[float] = 5.0
STREAM_READ_SIZE: Final[int] = 4096


class LCHubBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("lchub_bridge")

        default_port = "COM3" if os.name == "nt" else "/dev/ttyACM0"
        self.declare_parameter("port", os.environ.get("LCHUB_PORT", default_port))
        self.declare_parameter("slave_id", DEFAULT_SLAVE_ID)
        self.declare_parameter("stream_topic", DEFAULT_STREAM_TOPIC)
        self.declare_parameter("stream_enabled", True)
        self.declare_parameter("stream_poll_period_sec", DEFAULT_POLL_PERIOD_SEC)
        self.declare_parameter("read_timeout_sec", DEFAULT_READ_TIMEOUT_SEC)
        self.declare_parameter("modbus_timeout_sec", DEFAULT_MODBUS_TIMEOUT_SEC)
        self.declare_parameter("allowed_read_ranges", [])
        self.declare_parameter("allowed_write_ranges", [])

        self.port = self.get_parameter("port").get_parameter_value().string_value
        self.slave_id = self.get_parameter("slave_id").get_parameter_value().integer_value
        self.stream_topic = self.get_parameter("stream_topic").get_parameter_value().string_value
        self.stream_enabled = self.get_parameter("stream_enabled").get_parameter_value().bool_value
        self.stream_poll_period_sec = self.get_parameter("stream_poll_period_sec").get_parameter_value().double_value
        self.read_timeout_sec = self.get_parameter("read_timeout_sec").get_parameter_value().double_value
        self.modbus_timeout_sec = self.get_parameter("modbus_timeout_sec").get_parameter_value().double_value
        self.allowed_read_ranges = self._load_ranges("allowed_read_ranges")
        self.allowed_write_ranges = self._load_ranges("allowed_write_ranges")

        self.serial_lock = threading.Lock()
        self.receiver = FrameReceiver()
        self.stream_stop_event = threading.Event()
        self.last_stream_data_at = time.monotonic()
        self.last_stream_diagnostic_at = 0.0
        self.stream_started = False

        self.stream_publisher = self.create_publisher(Stream, self.stream_topic, 10)
        self.create_service(ReadHoldingRegisters, "read_holding_registers", self.handle_read_holding_registers)
        self.create_service(WriteSingleRegister, "write_single_register", self.handle_write_single_register)
        self.create_service(WriteMultipleRegisters, "write_multiple_registers", self.handle_write_multiple_registers)

        self.get_logger().info(f"Opening serial port {self.port}")
        self.serial_port = self._open_serial_port()
        self.get_logger().info(f"Serial port {self.port} opened")

        self.stream_thread: threading.Thread | None = None
        if self.stream_enabled:
            self.stream_thread = threading.Thread(target=self.stream_read_loop, name="lchub-stream", daemon=True)
            self.stream_thread.start()

        self.get_logger().info(f"Started lchub_bridge on {self.port} (slave_id={self.slave_id})")

    def _load_ranges(self, name: str) -> tuple[RegisterRange, ...]:
        try:
            raw_ranges = list(self.get_parameter(name).get_parameter_value().string_array_value)
        except ParameterUninitializedException:
            return ()
        try:
            return parse_register_ranges(raw_ranges)
        except ValueError as error:
            raise RuntimeError(f"Invalid parameter {name}: {error}") from error

    def _open_serial_port(self) -> Serial:
        try:
            return Serial(
                port=self.port,
                baudrate=SERIAL_BAUDRATE,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=self.read_timeout_sec,
                rtscts=False,
                dsrdtr=False,
                xonxoff=False,
            )
        except SerialException as error:
            raise RuntimeError(
                f"Failed to open serial port {self.port}. Set LCHUB_PORT or pass --ros-args -p port:=..."
            ) from error

    def stream_read_loop(self) -> None:
        while not self.stream_stop_event.is_set():
            if not self.serial_lock.acquire(timeout=self.read_timeout_sec):
                continue
            try:
                chunk = self.serial_port.read(STREAM_READ_SIZE)
            except Exception as error:
                self.get_logger().warning(f"Stream read error: {error}")
                self.serial_lock.release()
                continue
            self.serial_lock.release()

            now = time.monotonic()
            if not chunk:
                if (
                    now - self.last_stream_data_at >= STREAM_DIAGNOSTIC_INTERVAL_SEC
                    and now - self.last_stream_diagnostic_at >= STREAM_DIAGNOSTIC_INTERVAL_SEC
                ):
                    self.get_logger().warning("No stream bytes available on the serial port")
                    self.last_stream_diagnostic_at = now
                continue

            self.last_stream_data_at = now
            frames = self.receiver.feed(chunk)
            if not frames and now - self.last_stream_diagnostic_at >= STREAM_DIAGNOSTIC_INTERVAL_SEC:
                self.get_logger().warning(f"Read {len(chunk)} bytes but parsed 0 stream frames")
                self.last_stream_diagnostic_at = now
                continue

            for frame in frames:
                if not frame.crc_ok:
                    self.get_logger().warning("Dropped stream frame with invalid CRC")
                    continue
                if not self.stream_started:
                    self.get_logger().info(f"Published first stream frame with count={frame.count}")
                    self.stream_started = True
                self.stream_publisher.publish(self._to_stream_msg(frame))

    def _to_stream_msg(self, frame: StreamFrame) -> Stream:
        message = Stream()
        message.stamp = self.get_clock().now().to_msg()
        message.error_code = frame.error_code
        message.count = frame.count
        message.trigger = frame.trigger
        message.force_raw = list(frame.force_raw)
        message.force = list(frame.force)
        message.force_z_raw = frame.force_z_raw
        message.force_z = frame.force_z
        message.crc_ok = frame.crc_ok
        return message

    def handle_read_holding_registers(
        self,
        request: ReadHoldingRegisters.Request,
        response: ReadHoldingRegisters.Response,
    ) -> ReadHoldingRegisters.Response:
        if not is_span_allowed(self.allowed_read_ranges, request.address, request.count):
            response.ok = False
            response.error = f"read access denied for 0x{request.address:04X} count={request.count}"
            return response

        with self.serial_lock:
            try:
                response.values = read_holding_registers(
                    self.serial_port,
                    address=request.address,
                    count=request.count,
                    slave_id=self.slave_id,
                    timeout_sec=self.modbus_timeout_sec,
                )
                response.ok = True
            except Exception as error:
                response.ok = False
                response.error = str(error)
        return response

    def handle_write_single_register(
        self,
        request: WriteSingleRegister.Request,
        response: WriteSingleRegister.Response,
    ) -> WriteSingleRegister.Response:
        if not is_span_allowed(self.allowed_write_ranges, request.address, 1):
            response.ok = False
            response.error = f"write access denied for 0x{request.address:04X}"
            return response

        with self.serial_lock:
            try:
                response.echoed_value = write_single_register(
                    self.serial_port,
                    address=request.address,
                    value=request.value,
                    slave_id=self.slave_id,
                    timeout_sec=self.modbus_timeout_sec,
                )
                response.ok = True
            except Exception as error:
                response.ok = False
                response.error = str(error)
        return response

    def handle_write_multiple_registers(
        self,
        request: WriteMultipleRegisters.Request,
        response: WriteMultipleRegisters.Response,
    ) -> WriteMultipleRegisters.Response:
        count = len(request.values)
        if not is_span_allowed(self.allowed_write_ranges, request.address, count):
            response.ok = False
            response.error = f"write access denied for 0x{request.address:04X} count={count}"
            return response

        with self.serial_lock:
            try:
                response.written_count = write_multiple_registers(
                    self.serial_port,
                    address=request.address,
                    values=list(request.values),
                    slave_id=self.slave_id,
                    timeout_sec=self.modbus_timeout_sec,
                )
                response.ok = True
            except Exception as error:
                response.ok = False
                response.error = str(error)
        return response

    def destroy_node(self) -> bool:
        self.stream_stop_event.set()
        if self.stream_thread is not None and self.stream_thread.is_alive():
            self.stream_thread.join(timeout=self.read_timeout_sec + 0.1)
        if hasattr(self, "serial_port") and self.serial_port.is_open:
            self.serial_port.close()
            self.get_logger().info("Serial port closed")
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: LCHubBridgeNode | None = None
    try:
        node = LCHubBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
