"""Поиск одного и того же участка земли.

Шаблон снимается в момент захвата и дальше не подменяется кадром.
Иначе медленное обновление шаблона за час утаскивает точку.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Match:
    found: bool
    score: float
    du_px: float
    dv_px: float


class GroundLock:
    def __init__(self, template_px: int = 160, min_score: float = 0.45):
        if template_px < 32:
            raise ValueError("template_px должен быть не меньше 32")
        self.template_px = int(template_px)
        self.min_score = float(min_score)
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.template: np.ndarray | None = None
        self.alt_lock_m: float | None = None
        self.yaw_lock_rad: float | None = None

    @property
    def locked(self) -> bool:
        return self.template is not None

    def prepare(self, frame_bgr: np.ndarray) -> np.ndarray:
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        return self._clahe.apply(gray)

    def lock(self, gray: np.ndarray, alt_m: float, yaw_rad: float) -> None:
        crop = _center_crop(gray, self.template_px)
        if crop is None:
            raise ValueError("кадр меньше шаблона")
        self.template = crop.copy()
        self.alt_lock_m = float(alt_m)
        self.yaw_lock_rad = float(yaw_rad)

    def clear(self) -> None:
        self.template = None
        self.alt_lock_m = None
        self.yaw_lock_rad = None

    def center_is_textured(self, gray: np.ndarray) -> bool:
        """В центре есть рисунок, который можно запомнить. Ровный пол — нет."""
        crop = _center_crop(gray, self.template_px)
        if crop is None or crop.size == 0:
            return False
        if float(crop.std()) < 8.0:
            return False
        lap = cv2.Laplacian(crop, cv2.CV_32F)
        return float(lap.var()) >= 30.0

    def find(self, gray: np.ndarray, alt_m: float, yaw_rad: float) -> Match:
        if self.template is None or self.alt_lock_m is None or self.yaw_lock_rad is None:
            return Match(False, 0.0, 0.0, 0.0)
        if alt_m <= 0.05:
            return Match(False, 0.0, 0.0, 0.0)

        templ = self._templ_for(alt_m, yaw_rad)
        if templ is None:
            return Match(False, 0.0, 0.0, 0.0)
        if templ.shape[0] >= gray.shape[0] or templ.shape[1] >= gray.shape[1]:
            return Match(False, 0.0, 0.0, 0.0)

        scale = 0.5
        small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        small_t = cv2.resize(templ, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if small_t.shape[0] < 8 or small_t.shape[1] < 8:
            return Match(False, 0.0, 0.0, 0.0)
        if small_t.shape[0] >= small.shape[0] or small_t.shape[1] >= small.shape[1]:
            return Match(False, 0.0, 0.0, 0.0)

        rough = cv2.matchTemplate(small, small_t, cv2.TM_CCOEFF_NORMED)
        _, rough_score, _, rough_loc = cv2.minMaxLoc(rough)
        full_x = rough_loc[0] / scale
        full_y = rough_loc[1] / scale
        win = max(templ.shape[0], templ.shape[1])
        x0 = int(max(0, full_x - win))
        y0 = int(max(0, full_y - win))
        x1 = int(min(gray.shape[1], full_x + templ.shape[1] + win))
        y1 = int(min(gray.shape[0], full_y + templ.shape[0] + win))
        window = gray[y0:y1, x0:x1]
        if window.shape[0] <= templ.shape[0] or window.shape[1] <= templ.shape[1]:
            window = gray
            x0 = 0
            y0 = 0

        response = cv2.matchTemplate(window, templ, cv2.TM_CCOEFF_NORMED)
        _, score, _, loc = cv2.minMaxLoc(response)
        if score < self.min_score:
            return Match(False, float(score), 0.0, 0.0)

        px, py = _subpixel(response, loc[0], loc[1])
        center_u = x0 + px + templ.shape[1] * 0.5
        center_v = y0 + py + templ.shape[0] * 0.5
        du = center_u - (gray.shape[1] * 0.5)
        dv = center_v - (gray.shape[0] * 0.5)
        # Грубая оценка не должна расходиться с точной сильнее размера шаблона.
        if rough_score < self.min_score * 0.5 and score < 0.75:
            return Match(False, float(score), 0.0, 0.0)
        return Match(True, float(score), float(du), float(dv))

    def _templ_for(self, alt_m: float, yaw_rad: float) -> np.ndarray | None:
        assert self.template is not None
        assert self.alt_lock_m is not None
        assert self.yaw_lock_rad is not None
        scale = self.alt_lock_m / alt_m
        if not 0.4 <= scale <= 2.5:
            return None
        resized = cv2.resize(
            self.template,
            None,
            fx=scale,
            fy=scale,
            interpolation=cv2.INTER_LINEAR,
        )
        # Положительный курс по часовой сверху. В кадре с носом вверх земля
        # при этом поворачивается против часовой.
        angle_deg = math.degrees(yaw_rad - self.yaw_lock_rad)
        return _rotate_inscribed(resized, angle_deg)


def _center_crop(gray: np.ndarray, side: int) -> np.ndarray | None:
    h, w = gray.shape[:2]
    if h < side or w < side:
        return None
    y0 = (h - side) // 2
    x0 = (w - side) // 2
    return gray[y0 : y0 + side, x0 : x0 + side]


def _rotate_inscribed(image: np.ndarray, angle_deg: float) -> np.ndarray:
    """Поворот вокруг центра. Остаётся квадрат только из исходных пикселей."""
    h, w = image.shape[:2]
    center = (w * 0.5, h * 0.5)
    matrix = cv2.getRotationMatrix2D(center, angle_deg, 1.0)
    cos = abs(matrix[0, 0])
    sin = abs(matrix[0, 1])
    bound_w = int(round(h * sin + w * cos))
    bound_h = int(round(h * cos + w * sin))
    matrix[0, 2] += bound_w * 0.5 - center[0]
    matrix[1, 2] += bound_h * 0.5 - center[1]
    rotated = cv2.warpAffine(
        image,
        matrix,
        (bound_w, bound_h),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )
    ang = math.radians(angle_deg)
    side = int(min(h, w) / (abs(math.cos(ang)) + abs(math.sin(ang)) + 1e-6))
    side = max(16, min(side, bound_w, bound_h))
    if side % 2 == 1:
        side -= 1
    x0 = (bound_w - side) // 2
    y0 = (bound_h - side) // 2
    return rotated[y0 : y0 + side, x0 : x0 + side]


def _subpixel(response: np.ndarray, x: int, y: int) -> tuple[float, float]:
    h, w = response.shape[:2]
    if x <= 0 or y <= 0 or x >= w - 1 or y >= h - 1:
        return float(x), float(y)

    def shift(vm: float, v0: float, vp: float) -> float:
        denom = vm - 2.0 * v0 + vp
        if abs(denom) < 1e-6:
            return 0.0
        return 0.5 * (vm - vp) / denom

    dx = shift(float(response[y, x - 1]), float(response[y, x]), float(response[y, x + 1]))
    dy = shift(float(response[y - 1, x]), float(response[y, x]), float(response[y + 1, x]))
    return x + dx, y + dy
