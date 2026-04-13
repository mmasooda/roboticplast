"""Unit tests for TF-Luna frame parser."""

from __future__ import annotations

import struct

import pytest

from services.lidar_tfluna.tfluna import FRAME_HEADER, parse_frame


def _build_frame(dist_cm: int, amp: int, temp_raw: int) -> bytes:
    payload = FRAME_HEADER + struct.pack("<HHH", dist_cm, amp, temp_raw)
    checksum = sum(payload) & 0xFF
    return payload + bytes([checksum])


@pytest.mark.unit
def test_parse_valid_in_range() -> None:
    frame = _build_frame(dist_cm=150, amp=500, temp_raw=4000)
    r = parse_frame(frame)
    assert r is not None
    assert abs(r.distance_m - 1.50) < 1e-9
    assert r.amp == 500
    assert r.valid


@pytest.mark.unit
def test_parse_rejects_too_close() -> None:
    frame = _build_frame(dist_cm=10, amp=500, temp_raw=4000)
    r = parse_frame(frame)
    assert r is not None and not r.valid


@pytest.mark.unit
def test_parse_rejects_too_far() -> None:
    frame = _build_frame(dist_cm=900, amp=500, temp_raw=4000)
    r = parse_frame(frame)
    assert r is not None and not r.valid


@pytest.mark.unit
def test_parse_rejects_low_amp() -> None:
    frame = _build_frame(dist_cm=200, amp=50, temp_raw=4000)
    r = parse_frame(frame)
    assert r is not None and not r.valid


@pytest.mark.unit
def test_parse_bad_checksum_returns_none() -> None:
    frame = bytearray(_build_frame(200, 500, 4000))
    frame[-1] ^= 0xFF
    assert parse_frame(bytes(frame)) is None


@pytest.mark.unit
def test_parse_wrong_header_returns_none() -> None:
    frame = bytearray(_build_frame(200, 500, 4000))
    frame[0] = 0x00
    # recompute checksum to isolate the header rejection path
    frame[-1] = sum(frame[:8]) & 0xFF
    assert parse_frame(bytes(frame)) is None


@pytest.mark.unit
def test_parse_wrong_length() -> None:
    assert parse_frame(b"\x59\x59\x00") is None
