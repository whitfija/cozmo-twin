"""find colored sticker blobs. uses cv2 for now; the by-hand versions can replace it."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Blob:
    color: str
    x: float
    y: float
    area: float


def to_hsv(bgr: np.ndarray) -> np.ndarray:
    """float HSV: hue in degrees, saturation and value 0..1."""
    return cv2.cvtColor(bgr.astype(np.float32) / 255, cv2.COLOR_BGR2HSV)


def color_mask(hsv: np.ndarray, color: dict) -> np.ndarray:
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    low, high = color["hue"]
    in_hue = (h >= low) & (h <= high) if low <= high else (h >= low) | (h <= high)
    mask = in_hue & (s >= color["min_saturation"]) & (v >= color["min_value"])
    mask = mask.astype(np.uint8) * 255
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def find_blobs(mask: np.ndarray, name: str, limits: dict) -> list[Blob]:
    """round-ish (elliptical) blobs within the area limits."""
    blobs = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        area = cv2.contourArea(contour)
        if not limits["min_area_px"] <= area <= limits["max_area_px"] or len(contour) < 5:
            continue
        _, (a, b), _ = cv2.fitEllipse(contour)
        if area < limits["min_ellipse_fill"] * np.pi / 4 * a * b:
            continue
        m = cv2.moments(contour)
        blobs.append(Blob(name, m["m10"] / m["m00"], m["m01"] / m["m00"], area))
    return blobs
