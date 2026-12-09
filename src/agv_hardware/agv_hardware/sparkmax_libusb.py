#!/usr/bin/env python3
"""
Transporte direto `libusb-1.0` (`ctypes`) para REV SPARK MAX (`0483:a30e`, FW 24.0.1+).

Substitui o driver de kernel `gs_usb` quando o controlador não devolve `echo_id` em
`EP 0x81` após TX (o que trava a fila TX do `gs_usb` após 10 pacotes com `ENOBUFS`).
Opera diretamente sobre `EP 0x81 IN` e `EP 0x02 OUT` com quadros `gs_host_frame` de
20 bytes (`<IIBBBB8s`).
"""

import collections
import ctypes
import ctypes.util
import errno
import struct
import threading
import time
from typing import Any, List, Optional, Tuple

try:
    from agv_hardware.sparkmax_protocol import (
        CAN_EFF_FLAG,
        CAN_EFF_MASK,
        CAN_ERR_FLAG,
        CAN_RTR_FLAG,
        DEVICE_TYPE,
        FRAME_SIZE,
        MANUFACTURER,
        SPARKMAX_PID_CAN,
        SPARKMAX_VID,
        SparkMaxFrame,
        decode_header,
    )
except ImportError:
    from .sparkmax_protocol import (  # type: ignore
        CAN_EFF_FLAG,
        CAN_EFF_MASK,
        CAN_ERR_FLAG,
        CAN_RTR_FLAG,
        DEVICE_TYPE,
        FRAME_SIZE,
        MANUFACTURER,
        SPARKMAX_PID_CAN,
        SPARKMAX_VID,
        SparkMaxFrame,
        decode_header,
    )

# ==============================================================================
# Constantes do protocolo gs_usb e códigos de retorno libusb-1.0
# ==============================================================================
GS_HOST_FRAME_SIZE: int = 20
_GS_HOST_FRAME_STRUCT = struct.Struct('<IIBBBB8s')
_FRAME_12B_STRUCT = struct.Struct('<I8s')

_GS_USB_BREQ_HOST_FORMAT: int = 0
_GS_USB_BREQ_BITTIMING: int = 1
_GS_USB_BREQ_MODE: int = 2

_GS_CAN_MODE_RESET: int = 0
_GS_CAN_MODE_START: int = 1

_EP_IN: int = 0x81
_EP_OUT: int = 0x02

LIBUSB_SUCCESS: int = 0
LIBUSB_ERROR_IO: int = -1
LIBUSB_ERROR_INVALID_PARAM: int = -2
LIBUSB_ERROR_ACCESS: int = -3
LIBUSB_ERROR_NO_DEVICE: int = -4
LIBUSB_ERROR_NOT_FOUND: int = -5
LIBUSB_ERROR_BUSY: int = -6
LIBUSB_ERROR_TIMEOUT: int = -7
LIBUSB_ERROR_OVERFLOW: int = -8
LIBUSB_ERROR_PIPE: int = -9
LIBUSB_ERROR_INTERRUPTED: int = -10
LIBUSB_ERROR_NO_MEM: int = -11
LIBUSB_ERROR_NOT_SUPPORTED: int = -12
LIBUSB_ERROR_OTHER: int = -99


class libusb_device_descriptor(ctypes.Structure):
    """Estrutura C `struct libusb_device_descriptor` (18 bytes)."""

    _fields_ = [
        ('bLength', ctypes.c_uint8),
        ('bDescriptorType', ctypes.c_uint8),
        ('bcdUSB', ctypes.c_uint16),
        ('bDeviceClass', ctypes.c_uint8),
        ('bDeviceSubClass', ctypes.c_uint8),
        ('bDeviceProtocol', ctypes.c_uint8),
        ('bMaxPacketSize0', ctypes.c_uint8),
        ('idVendor', ctypes.c_uint16),
        ('idProduct', ctypes.c_uint16),
        ('bcdDevice', ctypes.c_uint16),
        ('iManufacturer', ctypes.c_uint8),
        ('iProduct', ctypes.c_uint8),
        ('iSerialNumber', ctypes.c_uint8),
        ('bNumConfigurations', ctypes.c_uint8),
    ]


def _configure_libusb_signatures(lib: Any) -> Any:
    """Define explicitamente `argtypes` e `restype` para 64-bit ARM (`aarch64`)."""
    lib.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
    lib.libusb_init.restype = ctypes.c_int

    lib.libusb_exit.argtypes = [ctypes.c_void_p]
    lib.libusb_exit.restype = None

    lib.libusb_get_device_list.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.POINTER(ctypes.c_void_p)),
    ]
    lib.libusb_get_device_list.restype = ctypes.c_ssize_t

    lib.libusb_free_device_list.argtypes = [
        ctypes.POINTER(ctypes.c_void_p),
        ctypes.c_int,
    ]
    lib.libusb_free_device_list.restype = None

    lib.libusb_get_device_descriptor.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(libusb_device_descriptor),
    ]
    lib.libusb_get_device_descriptor.restype = ctypes.c_int

    lib.libusb_get_bus_number.argtypes = [ctypes.c_void_p]
    lib.libusb_get_bus_number.restype = ctypes.c_uint8

    lib.libusb_get_device_address.argtypes = [ctypes.c_void_p]
    lib.libusb_get_device_address.restype = ctypes.c_uint8

    lib.libusb_open.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_void_p),
    ]
    lib.libusb_open.restype = ctypes.c_int

    lib.libusb_close.argtypes = [ctypes.c_void_p]
    lib.libusb_close.restype = None

    lib.libusb_set_auto_detach_kernel_driver.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
    ]
    lib.libusb_set_auto_detach_kernel_driver.restype = ctypes.c_int

    lib.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.libusb_claim_interface.restype = ctypes.c_int

    lib.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.libusb_release_interface.restype = ctypes.c_int

    lib.libusb_reset_device.argtypes = [ctypes.c_void_p]
    lib.libusb_reset_device.restype = ctypes.c_int

    lib.libusb_clear_halt.argtypes = [ctypes.c_void_p, ctypes.c_uint8]
    lib.libusb_clear_halt.restype = ctypes.c_int

    lib.libusb_control_transfer.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint16,
        ctypes.c_uint16,
        ctypes.c_void_p,
        ctypes.c_uint16,
        ctypes.c_uint,
    ]
    lib.libusb_control_transfer.restype = ctypes.c_int

    lib.libusb_bulk_transfer.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint8,
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_int),
        ctypes.c_uint,
    ]
    lib.libusb_bulk_transfer.restype = ctypes.c_int

    return lib


def _load_libusb() -> Optional[Any]:
    """Carrega `libusb-1.0.so.0` com fallback seguro quando ausente (ex.: Windows)."""
    for candidate in ('libusb-1.0.so.0', ctypes.util.find_library('usb-1.0')):
        if not candidate:
            continue
        try:
            lib = ctypes.CDLL(candidate)
            return _configure_libusb_signatures(lib)
        except OSError:
            continue
    return None


_libusb = _load_libusb()
HAS_LIBUSB: bool = _libusb is not None


def _parse_usb_port_id(port_name: str) -> Tuple[int, int]:
    """Extrai `(bus, dev_addr)` de identificadores no formato `usb:<bus>:<dev_addr>`."""
    parts = port_name.strip().split(':')
    if len(parts) != 3 or parts[0] != 'usb':
        raise ValueError(f'Identificador libusb inválido: {port_name!r} (esperado usb:<bus>:<addr>).')
    return (int(parts[1]), int(parts[2]))


def enumerate_sparkmax_usb_devices(
    vid: int = SPARKMAX_VID,
    pid: int = SPARKMAX_PID_CAN,
    lib: Optional[Any] = None,
) -> List[str]:
    """
    Enumera dispositivos USB `vid:pid` via `libusb_get_device_list` e retorna
    identificadores determinísticos ordenados no formato `usb:<bus>:<dev_addr>`.
    """
    usb = lib if lib is not None else _libusb
    if usb is None:
        return []

    ctx = ctypes.c_void_p()
    if usb.libusb_init(ctypes.byref(ctx)) != LIBUSB_SUCCESS:
        return []

    dev_list = ctypes.POINTER(ctypes.c_void_p)()
    found: List[Tuple[int, int, str]] = []
    try:
        count = usb.libusb_get_device_list(ctx, ctypes.byref(dev_list))
        if count < 0:
            return []
        for idx in range(int(count)):
            dev = dev_list[idx]
            if not dev:
                continue
            desc = libusb_device_descriptor()
            if usb.libusb_get_device_descriptor(dev, ctypes.byref(desc)) != LIBUSB_SUCCESS:
                continue
            if int(desc.idVendor) == vid and int(desc.idProduct) == pid:
                bus = int(usb.libusb_get_bus_number(dev))
                addr = int(usb.libusb_get_device_address(dev))
                found.append((bus, addr, f'usb:{bus}:{addr}'))
    finally:
        if dev_list:
            usb.libusb_free_device_list(dev_list, 1)
        usb.libusb_exit(ctx)

    found.sort(key=lambda item: (item[0], item[1]))
    return [item[2] for item in found]


class LibUsbSparkMaxTransport:
    """
    Transporte direto `libusb-1.0` em modo `gs_usb` para um REV SPARK MAX (`0483:a30e`).

    Gerencia o ciclo de vida completo (control transfers de bitrate/start, thread
    daemon leitora em `EP 0x81`, fila não-bloqueante `drain_frames()` e escrita
    em `EP 0x02` via `write_12b_burst()`).
    """

    def __init__(
        self,
        port_name: str,
        vid: int = SPARKMAX_VID,
        pid: int = SPARKMAX_PID_CAN,
        rx_timeout_ms: int = 50,
        tx_timeout_ms: int = 50,
        lib: Optional[Any] = None,
    ) -> None:
        usb = lib if lib is not None else _libusb
        if usb is None:
            raise RuntimeError('libusb-1.0.so.0 não está disponível neste sistema.')

        self._usb = usb
        self.port_name = port_name
        self._rx_timeout_ms = int(rx_timeout_ms)
        self._tx_timeout_ms = int(tx_timeout_ms)
        self._target_bus, self._target_addr = _parse_usb_port_id(port_name)

        self._ctx = ctypes.c_void_p()
        self._handle = ctypes.c_void_p()
        self._claimed = False
        self._closed = False
        self._stop_event = threading.Event()
        self._rx_lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._rx_queue: collections.deque = collections.deque(maxlen=512)
        self._rx_error: Optional[OSError] = None
        self._rx_thread: Optional[threading.Thread] = None

        rc = self._usb.libusb_init(ctypes.byref(self._ctx))
        if rc != LIBUSB_SUCCESS:
            raise OSError(errno.EIO, f'libusb_init falhou com código {rc}')

        try:
            self._open_and_configure(vid, pid)
        except Exception:
            self.close()
            raise

        self._rx_thread = threading.Thread(
            target=self._rx_loop,
            name=f'sparkmax_libusb_rx_{self._target_bus}_{self._target_addr}',
            daemon=True,
        )
        self._rx_thread.start()

    def _open_and_configure(self, vid: int, pid: int) -> None:
        dev_list = ctypes.POINTER(ctypes.c_void_p)()
        count = self._usb.libusb_get_device_list(self._ctx, ctypes.byref(dev_list))
        if count < 0:
            raise OSError(errno.EIO, f'libusb_get_device_list falhou com código {count}')

        opened = False
        try:
            for idx in range(int(count)):
                dev = dev_list[idx]
                if not dev:
                    continue
                desc = libusb_device_descriptor()
                if self._usb.libusb_get_device_descriptor(dev, ctypes.byref(desc)) != LIBUSB_SUCCESS:
                    continue
                if int(desc.idVendor) != vid or int(desc.idProduct) != pid:
                    continue
                bus = int(self._usb.libusb_get_bus_number(dev))
                addr = int(self._usb.libusb_get_device_address(dev))
                if bus == self._target_bus and addr == self._target_addr:
                    rc = self._usb.libusb_open(dev, ctypes.byref(self._handle))
                    if rc != LIBUSB_SUCCESS:
                        raise OSError(
                            errno.EACCES if rc == LIBUSB_ERROR_ACCESS else errno.EIO,
                            f'libusb_open({self.port_name}) falhou com código {rc}',
                        )
                    opened = True
                    break
        finally:
            if dev_list:
                self._usb.libusb_free_device_list(dev_list, 1)

        if not opened:
            raise FileNotFoundError(
                f'Dispositivo USB {self.port_name} ({vid:04x}:{pid:04x}) não encontrado.'
            )

        rc_detach = self._usb.libusb_set_auto_detach_kernel_driver(self._handle, 1)
        if rc_detach not in (LIBUSB_SUCCESS, LIBUSB_ERROR_NOT_SUPPORTED):
            raise OSError(errno.EIO, f'libusb_set_auto_detach_kernel_driver falhou: {rc_detach}')

        rc_claim = self._usb.libusb_claim_interface(self._handle, 0)
        if rc_claim != LIBUSB_SUCCESS:
            raise OSError(
                errno.EBUSY if rc_claim == LIBUSB_ERROR_BUSY else errno.EIO,
                f'libusb_claim_interface({self.port_name}, 0) falhou com código {rc_claim}',
            )
        self._claimed = True

        # Inicialização gs_usb: HOST_FORMAT -> BITTIMING (1 Mbps @ 36 MHz) -> MODE_START
        # Caso falhe por timeout/IO (ex.: -7/-1 após reset de hub), executa libusb_reset_device e tenta 1x mais.
        try:
            self._init_gs_usb_channel()
        except OSError:
            self._usb.libusb_reset_device(self._handle)
            time.sleep(0.15)
            rc_reclaim = self._usb.libusb_claim_interface(self._handle, 0)
            if rc_reclaim not in (LIBUSB_SUCCESS, LIBUSB_ERROR_BUSY):
                raise OSError(
                    errno.EIO,
                    f'libusb_claim_interface({self.port_name}, 0) após reset falhou com código {rc_reclaim}',
                )
            self._usb.libusb_clear_halt(self._handle, _EP_IN)
            self._usb.libusb_clear_halt(self._handle, _EP_OUT)
            self._init_gs_usb_channel()

    def _init_gs_usb_channel(self) -> None:
        self._control_out(_GS_USB_BREQ_HOST_FORMAT, 1, struct.pack('<I', 0x0000BEEF))
        self._control_out(_GS_USB_BREQ_BITTIMING, 0, struct.pack('<5I', 4, 4, 3, 1, 3))
        self._control_out(_GS_USB_BREQ_MODE, 0, struct.pack('<2I', _GS_CAN_MODE_START, 0))

    def _control_out(self, b_request: int, w_value: int, data: bytes) -> None:
        buf = ctypes.create_string_buffer(data, len(data))
        rc = self._usb.libusb_control_transfer(
            self._handle,
            0x41,
            b_request,
            w_value,
            0,
            ctypes.cast(buf, ctypes.c_void_p),
            len(data),
            500,
        )
        if rc < 0:
            raise OSError(
                errno.ENODEV if rc == LIBUSB_ERROR_NO_DEVICE else errno.EIO,
                f'libusb_control_transfer(req={b_request}) falhou com código {rc}',
            )

    def _decode_gs_host_frames(self, raw: bytes) -> List[SparkMaxFrame]:
        frames: List[SparkMaxFrame] = []
        usable_len = (len(raw) // GS_HOST_FRAME_SIZE) * GS_HOST_FRAME_SIZE
        for offset in range(0, usable_len, GS_HOST_FRAME_SIZE):
            _echo_id, can_id, _dlc, _ch, _fl, _res, data = _GS_HOST_FRAME_STRUCT.unpack_from(
                raw, offset
            )
            if can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG):
                continue
            header_u32 = can_id & CAN_EFF_MASK
            cmd_type, dev_type, mfr, api_class, api_index, api_10bit, dev_id = decode_header(
                header_u32
            )
            if dev_type != DEVICE_TYPE or mfr != MANUFACTURER:
                continue
            frames.append(
                SparkMaxFrame(
                    header_u32=header_u32,
                    cmd_type=cmd_type,
                    dev_type=dev_type,
                    mfr=mfr,
                    api_class=api_class,
                    api_index=api_index,
                    api_10bit=api_10bit,
                    device_id=dev_id,
                    payload=data,
                )
            )
        return frames

    def _rx_loop(self) -> None:
        buf = (ctypes.c_uint8 * 64)()
        buf_ptr = ctypes.cast(buf, ctypes.c_void_p)
        actual_len = ctypes.c_int(0)

        while not self._stop_event.is_set():
            actual_len.value = 0
            rc = self._usb.libusb_bulk_transfer(
                self._handle,
                _EP_IN,
                buf_ptr,
                64,
                ctypes.byref(actual_len),
                self._rx_timeout_ms,
            )
            if rc in (LIBUSB_ERROR_TIMEOUT, LIBUSB_ERROR_INTERRUPTED):
                continue
            if rc < 0:
                if self._stop_event.is_set():
                    break
                err_no = errno.ENODEV if rc == LIBUSB_ERROR_NO_DEVICE else errno.EIO
                with self._rx_lock:
                    self._rx_error = OSError(err_no, f'libusb RX error {rc} em {self.port_name}')
                break

            nbytes = int(actual_len.value)
            if nbytes >= GS_HOST_FRAME_SIZE:
                raw = bytes(buf[:nbytes])
                decoded = self._decode_gs_host_frames(raw)
                if decoded:
                    with self._rx_lock:
                        self._rx_queue.extend(decoded)

    def drain_frames(self) -> List[SparkMaxFrame]:
        """Drena todos os quadros recebidos sem bloquear (< 0.1 ms)."""
        with self._rx_lock:
            if self._rx_error is not None:
                raise self._rx_error
            if not self._rx_queue:
                return []
            frames = list(self._rx_queue)
            self._rx_queue.clear()
            return frames

    def write_12b_burst(self, raw_12b_burst: bytes) -> None:
        """Converte quadros de 12B (`<I8s`) em `gs_host_frame` (20B) e envia via `EP 0x02`."""
        if self._closed or not self._handle:
            raise OSError(errno.EBADF, f'Transporte libusb {self.port_name} fechado.')
        if not raw_12b_burst:
            return

        usable_len = (len(raw_12b_burst) // FRAME_SIZE) * FRAME_SIZE
        actual_len = ctypes.c_int(0)
        with self._tx_lock:
            for offset in range(0, usable_len, FRAME_SIZE):
                header_u32, payload = _FRAME_12B_STRUCT.unpack_from(raw_12b_burst, offset)
                can_id = (header_u32 & CAN_EFF_MASK) | CAN_EFF_FLAG
                gs_frame = _GS_HOST_FRAME_STRUCT.pack(0, can_id, 8, 0, 0, 0, payload)
                tx_buf = ctypes.create_string_buffer(gs_frame, GS_HOST_FRAME_SIZE)
                actual_len.value = 0
                rc = self._usb.libusb_bulk_transfer(
                    self._handle,
                    _EP_OUT,
                    ctypes.cast(tx_buf, ctypes.c_void_p),
                    GS_HOST_FRAME_SIZE,
                    ctypes.byref(actual_len),
                    self._tx_timeout_ms,
                )
                if rc == LIBUSB_ERROR_TIMEOUT:
                    continue
                if rc in (LIBUSB_ERROR_NO_DEVICE, LIBUSB_ERROR_PIPE, LIBUSB_ERROR_IO) or rc < 0:
                    err_no = errno.ENODEV if rc == LIBUSB_ERROR_NO_DEVICE else errno.EIO
                    raise OSError(err_no, f'libusb TX error {rc} em {self.port_name}')

    def close(self) -> None:
        """Encerra thread RX, envia `MODE_STOP`, libera interface e fecha contexto libusb."""
        if self._closed:
            return
        self._closed = True
        self._stop_event.set()

        if (
            self._rx_thread is not None
            and self._rx_thread.is_alive()
            and threading.current_thread() is not self._rx_thread
        ):
            self._rx_thread.join(timeout=0.3)

        if self._handle:
            if self._claimed:
                try:
                    self._control_out(
                        _GS_USB_BREQ_MODE, 0, struct.pack('<2I', _GS_CAN_MODE_RESET, 0)
                    )
                except Exception:
                    pass
                try:
                    self._usb.libusb_release_interface(self._handle, 0)
                except Exception:
                    pass
                self._claimed = False
            try:
                self._usb.libusb_close(self._handle)
            except Exception:
                pass
            self._handle = ctypes.c_void_p()

        if self._ctx:
            try:
                self._usb.libusb_exit(self._ctx)
            except Exception:
                pass
            self._ctx = ctypes.c_void_p()
