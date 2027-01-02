"""Reading, decoding and pacing the Go2's video."""

from clip import clip, KEY_EVERY, message
import cv2
from goaway_camera.stream import Decoder, Pacer, parse, to_jpeg
import numpy as np
import pytest


def test_parse_reads_the_layout_on_the_wire():
    assert parse(message(b'abcde', 720)) == (720, b'abcde')


@pytest.mark.parametrize('raw', [
    b'', b'\0\1\0\0', message(b'abcde', 720)[:-6], b'\0\0' + message(b'abcde', 720)[2:]])
def test_parse_refuses_what_is_not_a_frame(raw):
    with pytest.raises(ValueError):
        parse(raw)


def test_decoder_gives_every_frame_at_once():
    decoder = Decoder()
    assert all(decoder.feed(p) is not None for p in clip(15))


def test_decoder_waits_for_a_key_frame():
    decoder = Decoder()
    got = [decoder.feed(p) is not None for p in clip(15)[3:]]
    assert got == [i + 3 >= KEY_EVERY for i in range(12)]


def test_decoder_recovers_from_a_broken_stream():
    packets = clip(25)
    decoder = Decoder()
    decoder.feed(packets[0])
    decoder.feed(b'\0\0\0\1\x67\xff\xff\xff')
    assert decoder.feed(packets[KEY_EVERY]) is not None


def test_jpeg_keeps_size_and_picture():
    frame = Decoder().feed(clip(1)[0])
    img = cv2.imdecode(np.frombuffer(to_jpeg(frame, 50), np.uint8), cv2.IMREAD_COLOR)
    assert img.shape == (180, 320, 3)
    assert abs(float(img.mean()) - 40) < 4


def test_jpeg_quality_changes_the_size():
    frame = Decoder().feed(clip(1)[0])
    noise = type(frame).from_ndarray(
        np.random.default_rng(1).integers(0, 255, (180, 320, 3), np.uint8), format='bgr24')
    assert len(to_jpeg(noise, 20)) < len(to_jpeg(noise, 80))


@pytest.mark.parametrize('fps, want', [(10, 100), (5, 50), (30, 143)])
def test_pacer_keeps_the_average_rate(fps, want):
    pacer = Pacer(fps)
    assert abs(sum(pacer.due(100 + i / 14.3) for i in range(143)) - want) <= 1


def test_pacer_does_not_rush_after_a_gap():
    pacer = Pacer(10)
    assert pacer.due(0.0)
    assert [pacer.due(60 + i / 100) for i in range(10)].count(True) <= 2
