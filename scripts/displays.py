"""Frames for the dot matrix and the LED strip, as the pages send them."""

from __future__ import annotations

from typing import Any

MATRIX_ROWS, MATRIX_COLS = 8, 24
NUM_LEDS = 84
# Send periods inside the driver's timeouts (dot matrix pixels 5 s, text 6 s,
# LED frame 0.5 s), and how long a frame is held after the page stops asking.
MATRIX_RESEND_S = 1.0
LED_RESEND_S = 0.2
DISPLAY_HOLD_S = 3.0


def matrix_pixels(values: Any) -> list[int]:
    """192 values (0/1, row-major) from whatever the page sent."""
    flat = [1 if v else 0 for v in list(values)[: MATRIX_ROWS * MATRIX_COLS]]
    return flat + [0] * (MATRIX_ROWS * MATRIX_COLS - len(flat))


def led_bytes(colors: Any) -> bytes:
    """NUM_LEDS x RGB as the 252 bytes pit_node expects, clamped to 0..255."""
    out: list[int] = []
    for c in list(colors)[:NUM_LEDS]:
        out.extend(max(0, min(255, int(v))) for v in (list(c) + [0, 0, 0])[:3])
    return bytes(out + [0] * (NUM_LEDS * 3 - len(out)))


def led_colors(data: bytes) -> list[list[int]]:
    """[r, g, b] per LED from an LED frame."""
    values = iter(data[: NUM_LEDS * 3])
    return [list(c) for c in zip(values, values, values, strict=False)]
