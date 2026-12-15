"""Offline unit tests for the Phase 2 camera module (no Gazebo needed).

These test decoding, status logic and quality checks with synthetic messages.
They are NOT simulation evidence (see scripts/run_phase2_test.sh for that).
Run: .venv/bin/python -m pytest tests/test_camera.py -q
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.camera.frame import (BGR_INT8, L_INT8, RGB_INT8, RGBA_INT8,  # noqa: E402
                                     FrameFormatError, decode_image, frame_quality)
from perception.camera.gz_camera import NO_DATA, OK, STALE, GzCamera  # noqa: E402


def _msg(img_rgb: np.ndarray, fmt=RGB_INT8, sec=1, nsec=0, seq=None, data=None, step=0):
    h, w = img_rgb.shape[:2]
    kv = [SimpleNamespace(key="seq", value=[str(seq)])] if seq is not None else []
    header = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nsec=nsec), data=kv)
    return SimpleNamespace(width=w, height=h, pixel_format_type=fmt, step=step,
                           data=img_rgb.tobytes() if data is None else data, header=header)


def _textured(h=96, w=128):
    rng = np.random.default_rng(0)
    return rng.integers(0, 255, (h, w, 3), dtype=np.uint8)


def test_decode_rgb_to_bgr():
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0] = 200  # red channel
    out = decode_image(3, 2, RGB_INT8, rgb.tobytes())
    assert out.shape == (2, 3, 3) and out[0, 0, 2] == 200 and out[0, 0, 0] == 0


def test_decode_other_formats():
    assert decode_image(3, 2, BGR_INT8, bytes(18)).shape == (2, 3, 3)
    assert decode_image(3, 2, RGBA_INT8, bytes(24)).shape == (2, 3, 3)
    assert decode_image(3, 2, L_INT8, bytes(6)).shape == (2, 3, 3)


def test_decode_with_row_padding():
    data = bytes(range(8)) * 2          # 2 rows, step 8, width 2 RGB (6 bytes used)
    out = decode_image(2, 2, RGB_INT8, data, step=8)
    assert out.shape == (2, 2, 3)


@pytest.mark.parametrize("w,h,fmt,n", [(4, 4, RGB_INT8, 10), (4, 4, 13, 64),
                                       (0, 4, RGB_INT8, 0), (4, 4, 0, 48)])
def test_decode_rejects_bad_input(w, h, fmt, n):
    with pytest.raises(FrameFormatError):
        decode_image(w, h, fmt, bytes(n))


def test_status_no_data_ok_stale():
    clock = [100.0]
    cam = GzCamera("t", stale_after_s=1.0, clock=lambda: clock[0])
    assert cam.status() == NO_DATA and cam.latest() is None
    cam.on_image_msg(_msg(_textured(), sec=5, seq=7))
    assert cam.status() == OK
    f = cam.latest()
    assert f.seq == 7 and abs(f.sim_time - 5.0) < 1e-9 and f.wall_time == 100.0
    clock[0] = 101.5
    assert cam.status() == STALE
    assert cam.latest(max_age_s=1.0) is None and cam.latest() is not None


def test_bad_message_counted_not_crashing():
    cam = GzCamera("t", clock=lambda: 0.0)
    cam.on_image_msg(_msg(_textured(), data=b"\x00" * 7))
    st = cam.stats()
    assert st["decode_errors"] == 1 and st["frames"] == 0 and cam.status() == NO_DATA


def test_fps_and_gap():
    clock = [0.0]
    cam = GzCamera("t", clock=lambda: clock[0])
    for i in range(31):
        clock[0] = i / 30.0
        cam.on_image_msg(_msg(_textured(), seq=i))
    assert abs(cam.fps() - 30.0) < 0.5
    clock[0] += 2.0
    cam.on_image_msg(_msg(_textured(), seq=99))
    assert cam.stats()["max_gap_s"] >= 2.0


def test_quality_flags():
    assert frame_quality(_textured())["ok"]
    assert "too_dark" in frame_quality(np.zeros((96, 128, 3), np.uint8))["reasons"]
    assert "overexposed" in frame_quality(np.full((96, 128, 3), 255, np.uint8))["reasons"]
    assert "low_contrast" in frame_quality(np.full((96, 128, 3), 128, np.uint8))["reasons"]


def test_intrinsics_from_camera_info():
    cam = GzCamera("t")
    info = SimpleNamespace(width=1280, height=960,
                           intrinsics=SimpleNamespace(k=[539.9, 0, 640, 0, 539.9, 480, 0, 0, 1]))
    cam.on_info_msg(info)
    assert cam.intrinsics.fx == 539.9 and cam.intrinsics.cy == 480
