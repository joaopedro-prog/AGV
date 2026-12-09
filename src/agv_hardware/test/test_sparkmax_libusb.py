#!/usr/bin/env python3
"""Testes unitários com mocks para `sparkmax_libusb.py` e integração em `sparkmax_driver_node.py`."""

import ctypes
import importlib
import os
import struct
import sys
import types
import unittest
from unittest.mock import patch

# Garante importação do pacote `agv_hardware` a partir do workspace
_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from agv_hardware import sparkmax_libusb as libusb_mod  # noqa: E402
from agv_hardware.sparkmax_protocol import (  # noqa: E402
    API_FIRMWARE_QUERY,
    API_PERIODIC_STATUS_1,
    CAN_EFF_FLAG,
    CAN_ERR_FLAG,
    CAN_RTR_FLAG,
    SPARKMAX_PID_CAN,
    SPARKMAX_VID,
    build_usb_heartbeat_frame,
    build_velocity_frame,
    pack_frame_api,
    pack_header,
)


def _install_ros2_stubs() -> None:
    """Instala stubs mínimos de ROS 2 quando executado fora do container Linux."""
    if 'rclpy' in sys.modules:
        return

    rclpy_mod = types.ModuleType('rclpy')
    rclpy_node_mod = types.ModuleType('rclpy.node')

    class _FakeLogger:
        def info(self, *_args, **_kwargs):
            pass

        def warn(self, *_args, **_kwargs):
            pass

        def error(self, *_args, **_kwargs):
            pass

    class _FakeParam:
        def __init__(self, value):
            self.value = value

    class _FakeClock:
        def now(self):
            class _Now:
                def to_msg(self):
                    return types.SimpleNamespace(sec=0, nanosec=0)

            return _Now()

    class _FakeNode:
        def __init__(self, _name):
            self._params = {}

        def declare_parameter(self, name, value):
            self._params[name] = _FakeParam(value)

        def get_parameter(self, name):
            return self._params[name]

        def get_logger(self):
            return _FakeLogger()

        def get_clock(self):
            return _FakeClock()

        def create_publisher(self, *_args, **_kwargs):
            return types.SimpleNamespace(publish=lambda _m: None)

        def create_subscription(self, *_args, **_kwargs):
            return object()

        def create_client(self, *_args, **_kwargs):
            return types.SimpleNamespace(service_is_ready=lambda: False)

        def create_service(self, *_args, **_kwargs):
            return object()

        def create_timer(self, *_args, **_kwargs):
            return object()

        def destroy_node(self):
            pass

    rclpy_node_mod.Node = _FakeNode
    rclpy_mod.node = rclpy_node_mod
    rclpy_mod.init = lambda *_a, **_k: None
    rclpy_mod.spin = lambda *_a, **_k: None
    rclpy_mod.shutdown = lambda *_a, **_k: None
    sys.modules['rclpy'] = rclpy_mod
    sys.modules['rclpy.node'] = rclpy_node_mod

    for mod_name, attrs in (
        ('geometry_msgs', {}),
        ('geometry_msgs.msg', {'TransformStamped': object, 'Twist': lambda: types.SimpleNamespace(linear=types.SimpleNamespace(x=0.0), angular=types.SimpleNamespace(z=0.0))}),
        ('nav_msgs', {}),
        ('nav_msgs.msg', {'Odometry': object}),
        ('sensor_msgs', {}),
        ('sensor_msgs.msg', {'JointState': object}),
        ('std_msgs', {}),
        ('std_msgs.msg', {'Float32': lambda: types.SimpleNamespace(data=0.0), 'String': lambda: types.SimpleNamespace(data='')}),
        ('std_srvs', {}),
        ('std_srvs.srv', {'Trigger': types.SimpleNamespace(Request=object, Response=object)}),
        ('tf2_ros', {'TransformBroadcaster': lambda _node: types.SimpleNamespace(sendTransform=lambda _tf: None)}),
    ):
        m = types.ModuleType(mod_name)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[mod_name] = m


class _FakeLibUsb:
    """Simula a ABI da `libusb-1.0.so.0` para testes sem hardware real."""

    def __init__(self, devices, rx_packets=None, tx_rc=0):
        # devices: list of (ptr_id, bus, addr, vid, pid)
        self.devices = devices
        self.rx_packets = list(rx_packets or [])
        self.tx_rc = tx_rc
        self.control_calls = []
        self.bulk_out_calls = []
        self.auto_detach_calls = []
        self.claimed_ifaces = []
        self.released_ifaces = []
        self.reset_calls = []
        self.clear_halt_calls = []
        self.closed_handles = []
        self.exited_ctxs = []
        self._rx_idx = 0
        self._dev_map = {d[0]: d for d in devices}
        self._fail_first_host_format = False

    def libusb_init(self, ctx_p):
        ctx_p._obj.value = 0x1001
        return 0

    def libusb_exit(self, ctx):
        self.exited_ctxs.append(ctx)

    def libusb_get_device_list(self, _ctx, list_p):
        arr_type = ctypes.c_void_p * (len(self.devices) + 1)
        arr = arr_type(*[d[0] for d in self.devices], None)
        self._last_arr = arr
        ptr = ctypes.cast(arr, ctypes.POINTER(ctypes.c_void_p))
        ctypes.memmove(list_p, ctypes.byref(ptr), ctypes.sizeof(ctypes.c_void_p))
        return len(self.devices)

    def libusb_free_device_list(self, _list, _unref):
        pass

    def libusb_get_device_descriptor(self, dev_ptr, desc_p):
        _, _, _, vid, pid = self._dev_map[int(dev_ptr)]
        desc_p._obj.idVendor = vid
        desc_p._obj.idProduct = pid
        return 0

    def libusb_get_bus_number(self, dev_ptr):
        return self._dev_map[int(dev_ptr)][1]

    def libusb_get_device_address(self, dev_ptr):
        return self._dev_map[int(dev_ptr)][2]

    def libusb_open(self, dev_ptr, handle_p):
        handle_p._obj.value = 0x2000 + int(dev_ptr)
        return 0

    def libusb_close(self, handle):
        self.closed_handles.append(handle)

    def libusb_set_auto_detach_kernel_driver(self, handle, enable):
        self.auto_detach_calls.append((handle, enable))
        return 0

    def libusb_claim_interface(self, handle, iface):
        self.claimed_ifaces.append((handle, iface))
        return 0

    def libusb_release_interface(self, handle, iface):
        self.released_ifaces.append((handle, iface))
        return 0

    def libusb_reset_device(self, handle):
        self.reset_calls.append(handle)
        return 0

    def libusb_clear_halt(self, handle, endpoint):
        self.clear_halt_calls.append((handle, endpoint))
        return 0

    def libusb_control_transfer(self, handle, bm_req, b_req, w_val, w_idx, data_ptr, w_len, _timeout):
        raw = ctypes.string_at(data_ptr, w_len) if data_ptr and w_len > 0 else b''
        self.control_calls.append((handle, bm_req, b_req, w_val, w_idx, raw))
        if self._fail_first_host_format and b_req == 0:
            self._fail_first_host_format = False
            return libusb_mod.LIBUSB_ERROR_TIMEOUT
        return w_len

    def libusb_bulk_transfer(self, _handle, ep, data_ptr, length, actual_len_p, _timeout):
        if ep == 0x81:
            if self._rx_idx < len(self.rx_packets):
                pkt = self.rx_packets[self._rx_idx]
                self._rx_idx += 1
                if isinstance(pkt, int):
                    return pkt
                n = min(length, len(pkt))
                ctypes.memmove(data_ptr, pkt, n)
                actual_len_p._obj.value = n
                return 0
            return libusb_mod.LIBUSB_ERROR_TIMEOUT
        if ep == 0x02:
            raw = ctypes.string_at(data_ptr, length)
            self.bulk_out_calls.append(raw)
            actual_len_p._obj.value = length
            return self.tx_rc
        return libusb_mod.LIBUSB_ERROR_INVALID_PARAM


class TestSparkMaxLibUsb(unittest.TestCase):
    def test_has_libusb_is_bool(self):
        self.assertIsInstance(libusb_mod.HAS_LIBUSB, bool)

    def test_enumerate_filters_and_sorts(self):
        fake = _FakeLibUsb(
            devices=[
                (101, 1, 5, SPARKMAX_VID, SPARKMAX_PID_CAN),
                (102, 1, 2, 0x1234, 0x5678),
                (103, 1, 3, SPARKMAX_VID, SPARKMAX_PID_CAN),
            ]
        )
        ports = libusb_mod.enumerate_sparkmax_usb_devices(lib=fake)
        self.assertEqual(ports, ['usb:1:3', 'usb:1:5'])

    def test_transport_init_rx_tx_and_close(self):
        # Monta 1 pacote válido Status 1 (CAN ID=1) + 1 pacote ERR (deve ser ignorado)
        hdr_status1 = pack_header(6, 1, dev_id=1)
        payload_s1 = struct.pack('<fB3B', 868.6, 34, 0, 0, 0)
        gs_valid = struct.pack('<IIBBBB8s', 0, hdr_status1 | CAN_EFF_FLAG, 8, 0, 0, 0, payload_s1)
        gs_err = struct.pack('<IIBBBB8s', 0, hdr_status1 | CAN_ERR_FLAG, 8, 0, 0, 0, payload_s1)
        gs_rtr = struct.pack('<IIBBBB8s', 0, hdr_status1 | CAN_RTR_FLAG, 8, 0, 0, 0, payload_s1)

        fake = _FakeLibUsb(
            devices=[(101, 1, 3, SPARKMAX_VID, SPARKMAX_PID_CAN)],
            rx_packets=[gs_err + gs_rtr + gs_valid],
        )
        tr = libusb_mod.LibUsbSparkMaxTransport('usb:1:3', rx_timeout_ms=5, lib=fake)
        try:
            # Verifica inicialização gs_usb
            self.assertEqual(fake.auto_detach_calls[0][1], 1)
            self.assertEqual(fake.claimed_ifaces[0][1], 0)
            self.assertEqual(len(fake.control_calls), 3)
            self.assertEqual(fake.control_calls[0][1:4], (0x41, 0, 1))
            self.assertEqual(fake.control_calls[0][5], struct.pack('<I', 0x0000BEEF))
            self.assertEqual(fake.control_calls[1][1:4], (0x41, 1, 0))
            self.assertEqual(fake.control_calls[1][5], struct.pack('<5I', 4, 4, 3, 1, 3))
            self.assertEqual(fake.control_calls[2][1:4], (0x41, 2, 0))
            self.assertEqual(fake.control_calls[2][5], struct.pack('<2I', 1, 0))

            # Aguarda thread RX processar o pacote
            frames = []
            for _ in range(40):
                frames.extend(tr.drain_frames())
                if frames:
                    break
                ctypes.pythonapi.Py_IncRef  # no-op
                import time
                time.sleep(0.005)

            self.assertEqual(len(frames), 1)
            self.assertEqual(frames[0].api_10bit, API_PERIODIC_STATUS_1)
            self.assertEqual(frames[0].device_id, 1)

            # Testa TX: conversão de 12B -> 20B gs_host_frame
            burst_12b = build_velocity_frame(500.0, device_id=1) + build_usb_heartbeat_frame(True, device_id=1)
            tr.write_12b_burst(burst_12b)
            self.assertEqual(len(fake.bulk_out_calls), 2)
            echo_id, can_id, dlc, ch, fl, res, _data = struct.unpack('<IIBBBB8s', fake.bulk_out_calls[0])
            self.assertEqual(echo_id, 0)
            self.assertEqual(dlc, 8)
            self.assertTrue(bool(can_id & CAN_EFF_FLAG))
            self.assertEqual((ch, fl, res), (0, 0, 0))

            # Timeout transitório no TX não deve derrubar
            fake.tx_rc = libusb_mod.LIBUSB_ERROR_TIMEOUT
            tr.write_12b_burst(build_usb_heartbeat_frame(True, device_id=1))

            # NO_DEVICE no TX deve levantar OSError
            fake.tx_rc = libusb_mod.LIBUSB_ERROR_NO_DEVICE
            with self.assertRaises(OSError):
                tr.write_12b_burst(build_usb_heartbeat_frame(True, device_id=1))
        finally:
            tr.close()

        # Verifica MODE_STOP, release, close e exit
        self.assertEqual(fake.control_calls[-1][1:4], (0x41, 2, 0))
        self.assertEqual(fake.control_calls[-1][5], struct.pack('<2I', 0, 0))
        self.assertEqual(len(fake.released_ifaces), 1)
        self.assertEqual(len(fake.closed_handles), 1)
        self.assertEqual(len(fake.exited_ctxs), 1)

    def test_rx_no_device_raises_oserror_on_drain(self):
        fake = _FakeLibUsb(
            devices=[(101, 1, 3, SPARKMAX_VID, SPARKMAX_PID_CAN)],
            rx_packets=[libusb_mod.LIBUSB_ERROR_NO_DEVICE],
        )
        tr = libusb_mod.LibUsbSparkMaxTransport('usb:1:3', rx_timeout_ms=5, lib=fake)
        try:
            import time
            deadline = time.monotonic() + 0.5
            raised = False
            while time.monotonic() < deadline:
                try:
                    tr.drain_frames()
                    time.sleep(0.005)
                except OSError:
                    raised = True
                    break
            self.assertTrue(raised)
        finally:
            tr.close()

    def test_timeout_on_host_format_triggers_reset_and_recovers(self):
        fake = _FakeLibUsb(devices=[(101, 1, 88, SPARKMAX_VID, SPARKMAX_PID_CAN)])
        fake._fail_first_host_format = True
        tr = libusb_mod.LibUsbSparkMaxTransport('usb:1:88', rx_timeout_ms=5, lib=fake)
        try:
            self.assertEqual(len(fake.reset_calls), 1)
            self.assertEqual([ep for _h, ep in fake.clear_halt_calls], [0x81, 0x02])
            reqs = [c[2] for c in fake.control_calls]
            self.assertEqual(reqs, [0, 0, 1, 2])
        finally:
            tr.close()


class TestSparkMaxDriverLibUsbIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _install_ros2_stubs()
        cls.drv_mod = importlib.import_module('agv_hardware.sparkmax_driver_node')

    def test_driver_enumerates_probes_polls_and_writes_libusb(self):
        drv_mod = self.drv_mod

        class _MockLibUsbTransport:
            instances = []

            def __init__(self, port_name):
                self.port_name = port_name
                self.written = []
                self.closed = False
                self.raise_on_drain = False
                cid = 1 if port_name == 'usb:1:3' else 2
                self.frames = [
                    self._make_status1_frame(cid, 420.0),
                    self._make_fw_frame(cid),
                ]
                _MockLibUsbTransport.instances.append(self)

            @staticmethod
            def _make_status1_frame(cid, rpm):
                from agv_hardware.sparkmax_protocol import unpack_frame
                raw = pack_frame_api(
                    API_PERIODIC_STATUS_1,
                    struct.pack('<fB3B', rpm, 35, 0, 0, 0),
                    device_id=cid,
                )
                return unpack_frame(raw)

            @staticmethod
            def _make_fw_frame(cid):
                from agv_hardware.sparkmax_protocol import unpack_frame
                raw = pack_frame_api(
                    API_FIRMWARE_QUERY,
                    struct.pack('<BBBB4B', 24, 0, 0, 1, 0, 0, 0, 0),
                    device_id=cid,
                )
                return unpack_frame(raw)

            def write_12b_burst(self, data):
                self.written.append(data)

            def drain_frames(self):
                if self.raise_on_drain:
                    raise OSError('NO_DEVICE')
                out = list(self.frames)
                self.frames.clear()
                return out

            def close(self):
                self.closed = True

        with patch.object(drv_mod, 'HAS_LIBUSB', True), \
             patch.object(drv_mod, 'HAS_PYSERIAL', False), \
             patch.object(drv_mod, 'HAS_SOCKETCAN', False), \
             patch.object(drv_mod, 'enumerate_sparkmax_usb_devices', return_value=['usb:1:3', 'usb:1:5']), \
             patch.object(drv_mod, 'LibUsbSparkMaxTransport', _MockLibUsbTransport):
            node = drv_mod.SparkMaxDriverNode()
            try:
                self.assertTrue(node.left.connected)
                self.assertTrue(node.right.connected)
                self.assertEqual(node.left.transport, 'libusb')
                self.assertEqual(node.right.transport, 'libusb')
                self.assertEqual(node.left.port, 'usb:1:3')
                self.assertEqual(node.right.port, 'usb:1:5')
                self.assertEqual(node.left.detected_can_id, 1)
                self.assertEqual(node.right.detected_can_id, 2)
                self.assertEqual(node.left.firmware, '24.0.1')

                # Testa TX setpoint e E-Stop
                node.left.target_rpm = 300.0
                node._transmit_active_setpoint(node.left)
                self.assertGreaterEqual(len(node.left.usb_dev.written), 2)

                node._transmit_estop_disable(node.left)
                last_pkt = node.left.usb_dev.written[-1]
                self.assertGreaterEqual(len(last_pkt), 36)

                # Testa desconexão segura via drain_frames()
                node.left.usb_dev.raise_on_drain = True
                node._poll_channel_rx(node.left, 100.0)
                self.assertFalse(node.left.connected)
                self.assertIsNone(node.left.usb_dev)
            finally:
                node.destroy_node()


if __name__ == '__main__':
    unittest.main()
