"""Перевод смещения участка земли в локальные метры.

Позиция считается заново из кадра. Скорость здесь не интегрируется.
"""

from __future__ import annotations

import math


def focal_px(size_px: int, fov_deg: float) -> float:
    if size_px < 2:
        raise ValueError("размер кадра слишком мал")
    if not 1.0 < fov_deg < 179.0:
        raise ValueError("угол обзора должен быть между 1 и 179 градусами")
    return (size_px * 0.5) / math.tan(math.radians(fov_deg) * 0.5)


def pixels_to_body_m(
    du_px: float,
    dv_px: float,
    alt_m: float,
    fx: float,
    fy: float,
    mount_yaw_rad: float,
) -> tuple[float, float]:
    """Смещение центра шаблона относительно центра кадра → положение аппарата в осях корпуса.

    du > 0: шаблон правее центра. dv > 0: шаблон ниже центра.
    Верх кадра смотрит в сторону mount_yaw (по часовой от носа).
    """
    if alt_m <= 0 or fx <= 0 or fy <= 0:
        raise ValueError("высота и фокус должны быть положительными")
    du_m = du_px * alt_m / fx
    dv_m = dv_px * alt_m / fy
    c = math.cos(mount_yaw_rad)
    s = math.sin(mount_yaw_rad)
    # Аппарат сместился в сторону, противоположную сдвигу картинки.
    body_x = dv_m * c + du_m * s
    body_y = dv_m * s - du_m * c
    return body_x, body_y


def remove_tilt(
    body_x: float,
    body_y: float,
    roll_rad: float,
    pitch_rad: float,
    alt_m: float,
) -> tuple[float, float]:
    """Убрать кажущийся сдвиг из-за крена и тангажа.

    Положительный тангаж — нос вверх, положительный крен — правое крыло вниз.
    """
    tilt_x = -alt_m * math.tan(pitch_rad)
    tilt_y = alt_m * math.tan(roll_rad)
    return body_x - tilt_x, body_y - tilt_y


def body_to_ned(body_x: float, body_y: float, yaw_rad: float) -> tuple[float, float]:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    north = body_x * c - body_y * s
    east = body_x * s + body_y * c
    return north, east


def image_to_ned(
    du_px: float,
    dv_px: float,
    alt_m: float,
    fx: float,
    fy: float,
    roll_rad: float,
    pitch_rad: float,
    yaw_rad: float,
    mount_yaw_rad: float,
) -> tuple[float, float]:
    body_x, body_y = pixels_to_body_m(du_px, dv_px, alt_m, fx, fy, mount_yaw_rad)
    body_x, body_y = remove_tilt(body_x, body_y, roll_rad, pitch_rad, alt_m)
    return body_to_ned(body_x, body_y, yaw_rad)


def pose_covariance(sigma_xy_m: float, angle_err_rad: float) -> list[float]:
    """21 элемент верхней треугольной матрицы 6x6 так, как её читает ArduPilot.

    posErr = sqrt(c[0] + c[6] + c[11]), angErr = sqrt(c[15] + c[18] + c[20]).
    """
    if sigma_xy_m <= 0:
        raise ValueError("sigma_xy_m должен быть положительным")
    cov = [float("nan")] * 21
    half = (sigma_xy_m * sigma_xy_m) / 2.0
    cov[0] = half
    cov[6] = half
    cov[11] = 0.0
    third = (angle_err_rad * angle_err_rad) / 3.0
    cov[15] = third
    cov[18] = third
    cov[20] = third
    return cov


def euler_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Кватернион w, x, y, z из крена, тангажа и курса. Тот же порядок, что у ArduPilot."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return w, x, y, z
