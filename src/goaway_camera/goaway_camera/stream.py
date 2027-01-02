"""The Go2's front video: from its messages to JPEG pictures."""

import struct

import av
import cv2

HEAD = struct.Struct('<QII')    # time_frame, picture height, length; after the 4 byte CDR header
SPS = b'\0\0\1\x67'             # comes with every key frame


def parse(raw):
    """
    (picture height, H.264 data) of a serialized Go2FrontVideoData; else ValueError.

    Not as the .msg says (three arrays): on the wire each message has one size, 720 or 360.
    """
    if len(raw) < 4 + HEAD.size or raw[1] != 1:
        raise ValueError('not a video message')
    _stamp, height, size = HEAD.unpack_from(raw, 4)
    data = raw[4 + HEAD.size:4 + HEAD.size + size]
    if not data or len(data) != size:
        raise ValueError('video message cut short')
    return height, data


class Decoder:
    """H.264 to frames. Starts, and after an error restarts, at a key frame."""

    def __init__(self):
        self._codec = None

    def feed(self, data):
        """Every packet must come through here, in order: the newest frame, or None."""
        if self._codec is None:
            if SPS not in data:
                return None
            self._codec = av.CodecContext.create('h264', 'r')
            self._codec.thread_count = 1    # more threads would hold frames back
        try:
            frames = self._codec.decode(av.Packet(data))
        except av.FFmpegError:
            self._codec = None
            return None
        return frames[-1] if frames else None


def to_jpeg(frame, quality):
    ok, jpeg = cv2.imencode('.jpg', frame.to_ndarray(format='bgr24'),
                            [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError('JPEG encoding failed')
    return jpeg.tobytes()


class Pacer:
    """Picks frames so that their average rate is fps, whatever rate they come at."""

    def __init__(self, fps):
        self._period = 1.0 / fps
        self._next = 0.0

    def due(self, now):
        if now < self._next:
            return False
        self._next = max(self._next + self._period, now)
        return True
