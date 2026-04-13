"""Benewake TF-Luna driver — UART and I²C.

Datasheet: https://en.benewake.com/DataDownload/index_aid_2.html
Format (UART @ 115200 8N1, 100 Hz default):
  9-byte frame: 0x59 0x59 distL distH ampL ampH tempL tempH checksum
  distance in cm (little-endian uint16)
  amp: signal strength (reject < 100)
  temp: raw * 0.125 - 256 (°C)

For construction-site spray-only plastering the TF-Luna provides the wall-normal
standoff along the nozzle axis. Range 0.2–8 m, accuracy ±6 cm @ 0.2–3 m.
Intended role:
  - primary standoff signal (cross-checked against RGB-D)
  - contact-proximity interlock: if distance < d_min, retract immediately
  - dust/splatter tolerant: IR ToF, not active stereo
"""

from __future__ import annotations

import logging
import struct
import threading
import time
from dataclasses import dataclass

logger = logging.getLogger(__name__)

FRAME_HEADER = b"\x59\x59"
FRAME_LEN = 9
DEFAULT_SERIAL = "/dev/ttyTHS1"
DEFAULT_BAUD = 115_200


@dataclass(slots=True)
class TFLunaReading:
    distance_m: float
    amp: int
    temperature_c: float
    ts_monotonic: float
    valid: bool  # amp >= 100 and 0.2 ≤ d ≤ 8


def parse_frame(frame: bytes) -> TFLunaReading | None:
    if len(frame) != FRAME_LEN or not frame.startswith(FRAME_HEADER):
        return None
    # checksum = low byte of sum of first 8 bytes
    if (sum(frame[:8]) & 0xFF) != frame[8]:
        return None
    dist_cm, amp, temp_raw = struct.unpack_from("<HHH", frame, 2)
    d_m = dist_cm / 100.0
    t_c = temp_raw * 0.125 - 256.0
    valid = amp >= 100 and 0.2 <= d_m <= 8.0
    return TFLunaReading(
        distance_m=d_m,
        amp=int(amp),
        temperature_c=float(t_c),
        ts_monotonic=time.monotonic(),
        valid=valid,
    )


class TFLunaSerial:
    """Blocking serial reader. Pushes readings to a callback."""

    def __init__(self, port: str = DEFAULT_SERIAL, baud: int = DEFAULT_BAUD) -> None:
        self.port = port
        self.baud = baud
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last: TFLunaReading | None = None

    def start(self, on_reading: "callable[[TFLunaReading], None] | None" = None) -> None:
        import serial  # deferred: only required when start() is called

        self._serial = serial.Serial(self.port, self.baud, timeout=0.2)
        self._stop.clear()

        def run() -> None:
            buf = bytearray()
            while not self._stop.is_set():
                chunk = self._serial.read(64)
                if not chunk:
                    continue
                buf.extend(chunk)
                while len(buf) >= FRAME_LEN:
                    idx = buf.find(FRAME_HEADER)
                    if idx == -1:
                        buf.clear()
                        break
                    if len(buf) - idx < FRAME_LEN:
                        break
                    frame = bytes(buf[idx : idx + FRAME_LEN])
                    del buf[: idx + FRAME_LEN]
                    r = parse_frame(frame)
                    if r is None:
                        continue
                    self._last = r
                    if on_reading is not None:
                        try:
                            on_reading(r)
                        except Exception:  # noqa: BLE001
                            logger.exception("tfluna callback raised")

        self._thread = threading.Thread(target=run, name="tfluna-serial", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        if hasattr(self, "_serial"):
            self._serial.close()

    @property
    def last(self) -> TFLunaReading | None:
        return self._last


class TFLunaI2C:
    """I²C reader (bus 7 on Jetson Orin 40-pin header is typical)."""

    DEFAULT_ADDR = 0x10

    def __init__(self, bus: int = 7, address: int = DEFAULT_ADDR) -> None:
        self.bus_id = bus
        self.address = address

    def read_once(self) -> TFLunaReading:
        import smbus2  # deferred

        with smbus2.SMBus(self.bus_id) as bus:
            # Trigger a measurement and read 9-byte frame at register 0x00
            data = bus.read_i2c_block_data(self.address, 0x00, FRAME_LEN)
        r = parse_frame(bytes(data))
        if r is None:
            raise OSError("TF-Luna I2C: bad frame")
        return r
