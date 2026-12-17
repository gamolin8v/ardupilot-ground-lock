"""Проверка геометрии и поиска без автопилота и камеры."""

from __future__ import annotations

import math

import cv2
import numpy as np

from hold.geometry import image_to_ned, pose_covariance
from hold.mavlink_io import flight_mode_slot
from hold.tracker import GroundLock


def run() -> int:
    _test_level_shift()
    _test_tilt_cancels()
    _test_yaw_points_east()
    _test_mount_yaw()
    _test_covariance()
    _test_tracker_shift()
    _test_tracker_brightness()
    _test_tracker_yaw()
    _test_flight_mode_slot()
    _test_texture()
    print("selftest ok")
    return 0


def _test_flight_mode_slot() -> None:
    assert flight_mode_slot(0) is None
    assert flight_mode_slot(1000) == 0
    assert flight_mode_slot(1230) == 0
    assert flight_mode_slot(1231) == 1
    assert flight_mode_slot(1500) == 3
    assert flight_mode_slot(1700) == 4
    assert flight_mode_slot(1800) == 5


def _test_level_shift() -> None:
    fx = fy = 500.0
    alt = 400.0
    # Шаблон ушёл вниз на 10 px: аппарат сместился вперёд на 10/500*400 = 8 м.
    north, east = image_to_ned(0, 10, alt, fx, fy, 0, 0, 0, 0)
    assert abs(north - 8.0) < 1e-6, north
    assert abs(east) < 1e-6, east
    # Шаблон ушёл вправо на 10 px: аппарат сместился влево, на запад, на 8 м.
    north, east = image_to_ned(10, 0, alt, fx, fy, 0, 0, 0, 0)
    assert abs(north) < 1e-6, north
    assert abs(east - (-8.0)) < 1e-6, east


def _test_tilt_cancels() -> None:
    fx = fy = 500.0
    alt = 500.0
    pitch = math.radians(8)
    roll = math.radians(-5)
    du = -fx * math.tan(roll)
    dv = -fy * math.tan(pitch)
    north, east = image_to_ned(du, dv, alt, fx, fy, roll, pitch, 0.4, 0)
    assert abs(north) < 1e-6, north
    assert abs(east) < 1e-6, east


def _test_yaw_points_east() -> None:
    fx = fy = 500.0
    # Нос на восток, шаблон ушёл вниз кадра: смещение вперёд = восток.
    north, east = image_to_ned(0, 10, 400, fx, fy, 0, 0, math.pi / 2, 0)
    assert abs(north) < 1e-6, north
    assert abs(east - 8.0) < 1e-6, east


def _test_mount_yaw() -> None:
    fx = fy = 400.0
    # Камера повёрнута: верх кадра смотрит вправо по корпусу.
    # Шаблон ниже центра → аппарат сместился вправо, курс 0 → восток.
    north, east = image_to_ned(0, 10, 200, fx, fy, 0, 0, 0, math.pi / 2)
    assert abs(north) < 1e-6, north
    assert abs(east - 5.0) < 1e-6, east


def _test_covariance() -> None:
    cov = pose_covariance(2.0, 1.2)
    pos_err = math.sqrt(cov[0] + cov[6] + cov[11])
    ang_err = math.sqrt(cov[15] + cov[18] + cov[20])
    assert abs(pos_err - 2.0) < 1e-9
    assert abs(ang_err - 1.2) < 1e-9
    assert math.isnan(cov[1])


def _scene(shift_x: int = 0, shift_y: int = 0, angle_deg: float = 0.0, gain: float = 1.0) -> np.ndarray:
    rng = np.random.default_rng(7)
    base = rng.integers(0, 180, (480, 640), dtype=np.uint8)
    cv2.rectangle(base, (300, 220), (360, 300), 255, -1)
    cv2.circle(base, (250, 200), 18, 20, -1)
    cv2.line(base, (280, 180), (340, 260), 240, 3)
    matrix = cv2.getRotationMatrix2D((320, 240), angle_deg, 1.0)
    matrix[0, 2] += shift_x
    matrix[1, 2] += shift_y
    moved = cv2.warpAffine(base, matrix, (640, 480), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    moved = np.clip(moved.astype(np.float32) * gain, 0, 255).astype(np.uint8)
    return cv2.cvtColor(moved, cv2.COLOR_GRAY2BGR)


def _test_texture() -> None:
    lock = GroundLock(template_px=96)
    assert lock.center_is_textured(cv2.cvtColor(_scene(), cv2.COLOR_BGR2GRAY))
    assert not lock.center_is_textured(np.full((480, 640), 40, np.uint8))
    ramp = np.tile(np.linspace(0, 255, 640, dtype=np.float32), (480, 1)).astype(np.uint8)
    assert not lock.center_is_textured(ramp)


def _test_tracker_shift() -> None:
    lock = GroundLock(template_px=96, min_score=0.45)
    frame0 = _scene()
    gray0 = lock.prepare(frame0)
    lock.lock(gray0, alt_m=300, yaw_rad=0.2)
    found = lock.find(lock.prepare(_scene(shift_x=12, shift_y=-7)), alt_m=300, yaw_rad=0.2)
    assert found.found, found.score
    assert abs(found.du_px - 12) < 0.6, found
    assert abs(found.dv_px - (-7)) < 0.6, found


def _test_tracker_brightness() -> None:
    lock = GroundLock(template_px=96, min_score=0.45)
    gray0 = lock.prepare(_scene())
    lock.lock(gray0, alt_m=200, yaw_rad=0.0)
    found = lock.find(lock.prepare(_scene(shift_x=-5, shift_y=4, gain=1.4)), alt_m=200, yaw_rad=0.0)
    assert found.found, found.score
    assert abs(found.du_px - (-5)) < 0.8, found
    assert abs(found.dv_px - 4) < 0.8, found


def _test_tracker_yaw() -> None:
    lock = GroundLock(template_px=80, min_score=0.4)
    gray0 = lock.prepare(_scene())
    lock.lock(gray0, alt_m=250, yaw_rad=0.0)
    # Положительный курс: земля в кадре поворачивается против часовой, это +angle в OpenCV.
    found = lock.find(lock.prepare(_scene(angle_deg=12)), alt_m=250, yaw_rad=math.radians(12))
    assert found.found, found.score
    assert abs(found.du_px) < 2.0, found
    assert abs(found.dv_px) < 2.0, found
    # Масштаб от высоты: тот же участок становится меньше, центр остаётся.
    # На большей высоте тот же участок занимает меньше пикселей.
    higher = _scene()
    higher = cv2.cvtColor(higher, cv2.COLOR_BGR2GRAY)
    shrunk = cv2.warpAffine(
        higher,
        cv2.getRotationMatrix2D((320, 240), 0, 250 / 310),
        (640, 480),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REFLECT,
    )
    found_alt = lock.find(lock.prepare(cv2.cvtColor(shrunk, cv2.COLOR_GRAY2BGR)), alt_m=310, yaw_rad=0.0)
    assert found_alt.found, found_alt.score
    assert abs(found_alt.du_px) < 2.0 and abs(found_alt.dv_px) < 2.0, found_alt


if __name__ == "__main__":
    raise SystemExit(run())
