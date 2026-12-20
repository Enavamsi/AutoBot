"""Unit tests for ESP32Driver serial reconnect, telemetry watchdog, and parsing."""
import time
from unittest.mock import MagicMock, patch

import pytest
import rclpy

from my_robot_hardware.esp32_driver import ESP32Driver


class FakeSerial:
    def __init__(self, port, baudrate, timeout=0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.closed = False
        self.written = bytearray()
        self.rx = bytearray()
        self.raise_on_read = None
        self.raise_on_write = None

    @property
    def in_waiting(self):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        return len(self.rx)

    def read(self, n):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def write(self, data):
        if self.raise_on_write is not None:
            raise self.raise_on_write
        self.written += data

    def close(self):
        self.closed = True


@pytest.fixture(scope='module', autouse=True)
def ros_ctx():
    rclpy.init()
    yield
    rclpy.shutdown()


def _make_driver(serial_factory):
    with patch('my_robot_hardware.esp32_driver.serial.Serial', side_effect=serial_factory):
        return ESP32Driver()


def test_startup_without_port_does_not_crash_and_reconnects():
    created = []

    def fail_then_succeed(port, baudrate, timeout=0):
        if not created:
            created.append(None)
            raise OSError(2, 'No such file or directory')
        fake = FakeSerial(port, baudrate, timeout)
        created.append(fake)
        return fake

    node = _make_driver(fail_then_succeed)
    try:
        assert node.ser is None
        node.last_reconnect_attempt = time.monotonic() - 3.0
        with patch('my_robot_hardware.esp32_driver.serial.Serial', side_effect=fail_then_succeed):
            node.ramp_and_send()
        assert node.ser is not None
        assert len(created) == 2
    finally:
        node.destroy_node()


def test_valid_telemetry_publishes_odom_and_imu():
    fake = FakeSerial('/dev/esp32', 115200)
    odom_msgs = []
    imu_msgs = []

    node = _make_driver(lambda *a, **kw: fake)
    try:
        node.odom_pub = MagicMock(publish=odom_msgs.append)
        node.imu_pub = MagicMock(publish=imu_msgs.append)

        # flags=3 -> fw_configured (1) | imu_ok (2)
        fake.rx += (
            b'D,100000,0,0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,0.0,0.0,9.81,3,0,0\n'
            b'D,120000,10,10,0.0,0.0,0.0,1.0,0.0,0.0,0.0,0.0,0.0,9.81,3,0,0\n'
        )
        node.read_serial()

        assert node.fw_configured is True
        assert len(imu_msgs) == 2
        assert len(odom_msgs) == 1
        assert odom_msgs[0].header.frame_id == 'odom'
        assert odom_msgs[0].child_frame_id == 'base_footprint'
        assert odom_msgs[0].pose.pose.position.x > 0.0
    finally:
        node.destroy_node()


def test_errno5_disconnects_resets_state_and_reconnects():
    ports = []

    def make_port(port, baudrate, timeout=0):
        f = FakeSerial(port, baudrate, timeout)
        ports.append(f)
        return f

    node = _make_driver(make_port)
    try:
        node.fw_configured = True
        node.last_us = 100000
        node.last_l = 10
        node.last_r = 10

        ports[0].raise_on_read = OSError(5, 'Input/output error')
        node.read_serial()

        assert ports[0].closed is True
        assert node.ser is None
        assert node.fw_configured is False
        assert node.last_us is None

        node.last_reconnect_attempt = time.monotonic() - 3.0
        with patch('my_robot_hardware.esp32_driver.serial.Serial', side_effect=make_port):
            node.ramp_and_send()
        assert node.ser is ports[1]
    finally:
        node.destroy_node()


def test_telemetry_watchdog_reopens_wedged_serial_link():
    ports = []

    def make_port(port, baudrate, timeout=0):
        f = FakeSerial(port, baudrate, timeout)
        ports.append(f)
        return f

    node = _make_driver(make_port)
    try:
        # Simulate truncated bytes arriving with no newline for > 3s.
        ports[0].rx += b'D,857769,0,0,0.0000,0.0000,0.000' * 160
        node.read_serial()
        assert len(node.rx) == 0  # cleared on overflow

        node.last_telem_rx = time.monotonic() - 3.5
        node.ramp_and_send()
        assert ports[0].closed is True
        assert node.ser is None
    finally:
        node.destroy_node()
