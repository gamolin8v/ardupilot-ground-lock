"""Проверка поиска участка без полётника и без курса.

Захват по центру кадра при запуске, дальше поиск того же участка 30 секунд.
Курс и высота не используются, поэтому видно, держится ли сама картинка.
Кадры с рамкой пишутся в ~/probe/: lock.jpg и last.jpg раз в секунду.
Запуск: python3 probe.py   (службу hold перед этим остановить)
        python3 probe.py yaw   — участок поворачивается по курсу полётника, как в службе
"""

from __future__ import annotations

import math
import os
import signal
import sys
import time
from pathlib import Path

import cv2

from hold.app import FrameGrabber, _open_camera
from hold.tracker import GroundLock

URL = "rtsp://192.168.144.25:8554/main.264"
TEMPLATE_PX = 160
DURATION_S = 30.0
OUT = Path.home() / "probe"

_stop = False


def _on_signal(_sig, _frame) -> None:
    global _stop
    _stop = True


def main() -> None:
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    link = None
    if "yaw" in sys.argv[1:]:
        from hold.mavlink_io import VehicleLink

        link = VehicleLink("/dev/serial0", 921600, (55.7558, 37.6173, 0.0))
        link.connect()
        time.sleep(1.0)
        print(f"полётник на связи, курс {math.degrees(link.snapshot().yaw):.0f}°")

    def yaw_now() -> float:
        return 0.0 if link is None else link.snapshot().yaw

    try:
        cap = _open_camera(URL, 1280, 720)
    except RuntimeError as exc:
        print(exc)
        return
    OUT.mkdir(exist_ok=True)
    # Камеру читает отдельный поток: поиск медленнее потока, и при чтении
    # в том же цикле кадры копятся, пока камера не остановит передачу.
    grabber = FrameGrabber(cap, 1280, 720)

    # После подключения H.265 даёт битые кадры до первого опорного кадра.
    # Захват по такому кадру потом не совпадает ни с чем.
    print("жду 3 с, пока поток станет чистым. Держи камеру неподвижно")
    first_seq = None
    ready_at = None
    deadline = time.monotonic() + 15.0
    frame = None
    seq = 0
    while time.monotonic() < deadline:
        ok, frame, seq = grabber.latest()
        if ok and first_seq is None:
            first_seq = seq
            ready_at = time.monotonic() + 3.0
        if ready_at is not None and time.monotonic() >= ready_at:
            break
        time.sleep(0.05)
    if frame is None or ready_at is None:
        print("нет кадров от камеры")
        return

    lock = GroundLock(TEMPLATE_PX, 0.45)
    gray = lock.prepare(frame)
    yaw_lock = yaw_now()
    lock.lock(gray, 10.0, yaw_lock)
    h, w = gray.shape
    half = TEMPLATE_PX // 2
    view = frame.copy()
    cv2.rectangle(view, (w // 2 - half, h // 2 - half), (w // 2 + half, h // 2 + half), (0, 220, 255), 2)
    cv2.imwrite(str(OUT / "lock.jpg"), view)
    print(f"захват по центру, кадр {w}x{h}. 5 с держи, потом сдвинь на 30 см и верни. Через {DURATION_S:.0f} с выход сам")

    start = time.monotonic()
    last_save = 0.0
    last_print = 0.0
    last_new = start
    seen = seq
    while not _stop and time.monotonic() - start < DURATION_S:
        ok, frame, seq = grabber.latest()
        now = time.monotonic()
        if not ok or seq == seen:
            if now - last_new > 1.0 and now - last_print >= 1.0:
                print(f"{now - start:4.1f}с  кадры не идут уже {now - last_new:.1f} с")
                last_print = now
            time.sleep(0.01)
            continue
        seen = seq
        last_new = now
        yaw = yaw_now()
        match = lock.find(lock.prepare(frame), 10.0, yaw)
        if now - last_print >= 0.2:
            state = "есть" if match.found else "нет"
            turn = math.degrees(yaw - yaw_lock)
            print(
                f"{now - start:4.1f}с  найден={state}  score={match.score:.2f}  "
                f"du={match.du_px:+.0f}px  dv={match.dv_px:+.0f}px  поворот={turn:+.0f}°"
            )
            last_print = now
        if now - last_save >= 1.0:
            view = frame.copy()
            if match.found:
                x = int(w / 2 + match.du_px)
                y = int(h / 2 + match.dv_px)
                cv2.rectangle(view, (x - half, y - half), (x + half, y + half), (0, 220, 0), 2)
            cv2.putText(view, f"score {match.score:.2f}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 220, 0), 2)
            cv2.imwrite(str(OUT / "last.jpg"), view)
            last_save = now
    print("готово, кадры в ~/probe/")


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    # Закрытие RTSP в OpenCV может зависнуть, процессу достаточно выйти.
    os._exit(0)
