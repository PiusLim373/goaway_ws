"""H.264 clips as the Go2 sends them, made here: no real footage in the repo."""

from fractions import Fraction
import struct

import av
import numpy as np

KEY_EVERY = 10


def clip(n, width=320, height=180):
    """Make n access units (bytes), a key frame every KEY_EVERY, getting brighter."""
    enc = av.CodecContext.create('libx264', 'w')
    enc.width, enc.height, enc.pix_fmt = width, height, 'yuv420p'
    enc.time_base, enc.framerate = Fraction(1, 15), Fraction(15, 1)
    enc.options = {'preset': 'ultrafast', 'tune': 'zerolatency',
                   'x264-params': f'keyint={KEY_EVERY}:scenecut=0'}
    out = []
    for i in range(n):
        img = np.full((height, width, 3), 40 + i * 4 % 200, np.uint8)
        frame = av.VideoFrame.from_ndarray(img, format='bgr24')
        frame.pts = i
        out += [bytes(p) for p in enc.encode(frame)]
    return out


def message(h264, height, stamp=7):
    """Pack it as on the wire: CDR header, time_frame, height, length, data, padding."""
    raw = b'\0\1\0\0' + struct.pack('<QII', stamp, height, len(h264)) + h264
    return raw + b'\0' * (-len(raw) % 4)
