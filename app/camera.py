"""Independent USB JPEG receiver; no motor or mission dependencies."""
import logging
import os
import struct
import time
from threading import Lock, Thread

from litestar import get, Response

DEVICE = os.getenv('CTD_CAMERA_DEVICE', '/dev/ttyACM0')
MAGIC = b'CTD1'
MAX_FRAME = 256 * 1024
STALE = 2.0
_lock = Lock()
_frame = None
_stamp = 0.0
_connected = False
_error = 'Waiting for camera'


def _packets(buffer):
    while True:
        pos = buffer.find(MAGIC)
        if pos < 0:
            del buffer[:-3]
            return
        del buffer[:pos]
        if len(buffer) < 8:
            return
        size = struct.unpack_from('<I', buffer, 4)[0]
        if not 4 <= size <= MAX_FRAME:
            del buffer[:1]
            continue
        if len(buffer) < 8 + size:
            return
        jpeg = bytes(buffer[8:8 + size])
        if jpeg.startswith(b'\xff\xd8') and jpeg.endswith(b'\xff\xd9'):
            del buffer[:8 + size]
            yield jpeg
        else:
            del buffer[:1]


def _worker():
    global _frame, _stamp, _connected, _error
    while True:
        try:
            import serial
            with serial.Serial(DEVICE, 115200, timeout=0.2) as port:
                with _lock:
                    _connected = True
                    _error = None
                buffer = bytearray()
                last_data = time.monotonic()
                while True:
                    chunk = port.read(4096)
                    if chunk:
                        last_data = time.monotonic()
                        buffer.extend(chunk)
                        for jpeg in _packets(buffer):
                            with _lock:
                                _frame, _stamp = jpeg, time.monotonic()
                    elif time.monotonic() - last_data > STALE:
                        buffer.clear()
        except Exception as exc:
            with _lock:
                _connected = False
                _frame = None
                _error = str(exc)
            logging.getLogger(__name__).warning('Camera unavailable: %s', exc)
            time.sleep(2)


def start_camera():
    Thread(target=_worker, name='ctd-camera', daemon=True).start()


@get('/camera/status', sync_to_thread=False)
def camera_status() -> dict:
    with _lock:
        age = time.monotonic() - _stamp if _frame is not None else None
        return {'connected': _connected, 'live': _connected and age is not None and age < STALE,
                'age_s': age, 'device': DEVICE, 'error': _error}


@get('/camera/frame', sync_to_thread=False)
def camera_frame() -> Response:
    with _lock:
        frame = _frame if _connected and time.monotonic() - _stamp < STALE else None
    headers = {'Cache-Control': 'no-store'}
    if frame is None:
        return Response(content=b'', status_code=503, media_type='application/octet-stream', headers=headers)
    return Response(content=frame, media_type='image/jpeg', headers=headers)
