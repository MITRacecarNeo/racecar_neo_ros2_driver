"""
What the dashboards draw on camera pictures: a line, markers, objects and their sizes.

Colors are BGR and match the pages' tokens. `scale` is the picture's width
divided by the width of the picture that was searched.
"""

from __future__ import annotations

from typing import Any

import cv2
import numpy as np
from racecar_neo_ros2_driver import imaging
from racecar_neo_ros2_driver.behaviors import LineSight
from racecar_neo_ros2_driver.module_program import side

ORANGE = (75, 154, 244)
GOLD = (74, 184, 255)
RED = (71, 60, 246)
GRAY = (200, 200, 200)
INK = (32, 31, 35)


def dashed_box(img: np.ndarray, x0: int, y0: int, x1: int, y1: int) -> None:
    dash, gap = 8, 6
    for a in range(x0, x1, dash + gap):
        for y in (y0, y1):
            cv2.line(img, (a, y), (min(a + dash, x1), y), GOLD, 2)
    for a in range(y0, y1, dash + gap):
        for x in (x0, x1):
            cv2.line(img, (x, a), (x, min(a + dash, y1)), GOLD, 2)


def draw_label(img: np.ndarray, x: int, y: int, text: str, color: tuple[int, int, int]) -> None:
    """Draw a label whose bottom left corner is (x, y), kept inside the picture."""
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    top, x = max(0, y - th - 8), max(0, min(img.shape[1] - tw - 8, x))
    cv2.rectangle(img, (x, top), (x + tw + 8, top + th + 8), color, -1)
    at = (x + 4, top + th + 4)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.45, INK, 1, cv2.LINE_AA)


def draw_stop_size(
    img: np.ndarray, scale: float, target: dict[str, Any] | None, stop_size: float
) -> None:
    """Draw the target's box at the stop size around its center."""
    h, w = img.shape[:2]
    if target is None or target['w'] * target['h'] <= 0:
        return
    grow = (stop_size * w * h / (target['w'] * target['h'] * scale * scale)) ** 0.5
    cx, cy = target['cx'] * scale, target['cy'] * scale
    half_w, half_h = target['w'] * scale * grow / 2, target['h'] * scale * grow / 2
    dashed_box(
        img,
        max(1, int(cx - half_w)),
        max(1, int(cy - half_h)),
        min(w - 2, int(cx + half_w)),
        min(h - 2, int(cy + half_h)),
    )


def draw_markers(
    img: np.ndarray,
    scale: float,
    found: list[dict[str, Any]],
    target: dict[str, Any] | None,
    sizes: bool = False,
) -> None:
    """Draw the markers' outlines and IDs; `sizes` adds the target's size in pixels."""
    for d in sorted(found, key=lambda d: d is target):
        color = ORANGE if d is target else GRAY
        points = np.rint(d['corners'] * scale).astype(np.int32)
        cv2.polylines(img, [points], True, color, 3 if d is target else 1, cv2.LINE_AA)
        x, y = points.min(axis=0)
        more = f'  {side(d):.0f} px' if sizes and d is target else ''
        draw_label(img, int(x), int(y), f'ID {d["label"]}{more}', color)


def draw_objects(
    img: np.ndarray,
    scale: float,
    found: list[dict[str, Any]],
    target: dict[str, Any] | None,
    sizes: bool = False,
) -> None:
    """Draw the objects' boxes, classes and scores; `sizes` adds the target's size in pixels."""
    for d in sorted(found, key=lambda d: d is target):
        color = ORANGE if d is target else GRAY
        x0, y0 = int((d['cx'] - d['w'] / 2) * scale), int((d['cy'] - d['h'] / 2) * scale)
        x1, y1 = int((d['cx'] + d['w'] / 2) * scale), int((d['cy'] + d['h'] / 2) * scale)
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 3 if d is target else 1)
        more = f'  {side(d):.0f} px' if sizes and d is target else ''
        draw_label(img, x0, y0, f'{d["label"]} {d["score"]:.2f}{more}', color)


def draw_crop(img: np.ndarray, scale: float, sight: LineSight) -> None:
    corner = (img.shape[1] - 1, int(sight.bottom * scale) - 1)
    cv2.rectangle(img, (0, int(sight.top * scale)), corner, GOLD, 1)


def draw_line(img: np.ndarray, scale: float, sight: LineSight) -> None:
    """Draw the crop area, the picture's center and the line found with its offset."""
    draw_crop(img, scale, sight)
    middle = img.shape[1] // 2
    cv2.line(img, (middle, 0), (middle, img.shape[0]), GRAY, 1)
    if sight.contour is None or sight.center is None:
        return
    x, y = (int(v * scale) for v in sight.center)
    cv2.drawContours(img, [(sight.contour * scale).astype(np.int32)], -1, RED, 2)
    cv2.circle(img, (x, y), 5, RED, -1)
    cv2.line(img, (middle, y), (x, y), RED, 1)


def mask_picture(sight: LineSight, width: int) -> np.ndarray:
    """Return the whole picture's mask, so the threshold shows outside the crop area too."""
    shade = cv2.cvtColor(sight.mask, cv2.COLOR_GRAY2BGR)
    if shade.shape[1] != width:
        shade = imaging.fit_width(shade, width, nearest=True)
    draw_crop(shade, shade.shape[1] / sight.mask.shape[1], sight)
    return shade
