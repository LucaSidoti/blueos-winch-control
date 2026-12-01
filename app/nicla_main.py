# Save as main.py ON THE NICLA VISION, not in the extension.
import csi
import time
import pyb
import struct

camera = csi.CSI()
camera.reset()
camera.pixformat(csi.RGB565)
camera.framesize(csi.QVGA)
camera.snapshot(time=2000)
usb = pyb.USB_VCP()


def send_all(data):
    view = memoryview(data)
    offset = 0
    while offset < len(view):
        sent = usb.send(view[offset:], timeout=500)
        if not sent:
            return False
        offset += sent
    return True


while True:
    start = time.ticks_ms()
    if usb.isconnected():
        try:
            jpeg = camera.snapshot().compress(quality=50)
            payload = jpeg.bytearray()
            if send_all(b'CTD1' + struct.pack('<I', len(payload))):
                send_all(payload)
        except OSError:
            time.sleep_ms(200)
    elapsed = time.ticks_diff(time.ticks_ms(), start)
    time.sleep_ms(max(0, 100 - elapsed))
