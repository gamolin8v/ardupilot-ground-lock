"""Захват участка земли и выдача положения в ArduPilot."""

from __future__ import annotations

import csv
import math
import os
import threading
import time
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import yaml
from pymavlink import mavutil

from hold.geometry import focal_px, image_to_ned
from hold.mavlink_io import LOITER_MODE, VehicleLink, flight_mode_slot, tilt_too_steep
from hold.tracker import GroundLock

_LOG_HEADER = [
    "t",
    "locked",
    "score",
    "north_m",
    "east_m",
    "alt_m",
    "quality",
    "mode",
    "switch",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "dyaw_deg",
    "scale",
    "du_px",
    "dv_px",
]


@dataclass
class Settings:
    camera_source: str | int
    width: int
    height: int
    hfov_deg: float
    mount_yaw_deg: float
    port: str
    baud: int
    lock_on: str
    lock_channel: int
    pwm_on: int
    pwm_off: int
    template_px: int
    min_score: float
    grace_s: float
    max_speed_m_s: float
    alt_min_m: float
    alt_max_m: float
    alt_override_m: float
    origin_lat: float
    origin_lon: float
    origin_alt_m: float
    rate_hz: float
    sigma_m: float
    show: bool
    preview_port: int
    log_csv: str

    @classmethod
    def load(cls, path: str) -> "Settings":
        with open(path, "r", encoding="utf-8") as handle:
            raw = yaml.safe_load(handle)
        cam = raw["camera"]
        link = raw["link"]
        lock = raw["lock"]
        alt = raw["altitude"]
        origin = raw["origin"]
        out = raw["output"]
        source = cam["source"]
        if isinstance(source, str) and source.isdigit():
            source = int(source)
        return cls(
            camera_source=source,
            width=int(cam["width"]),
            height=int(cam["height"]),
            hfov_deg=float(cam["hfov_deg"]),
            mount_yaw_deg=float(cam["mount_yaw_deg"]),
            port=str(link["port"]),
            baud=int(link["baud"]),
            lock_on=str(lock.get("on", "loiter")).strip().lower(),
            lock_channel=int(lock["channel"]),
            pwm_on=int(lock["pwm_on"]),
            pwm_off=int(lock["pwm_off"]),
            template_px=int(lock["template_px"]),
            min_score=float(lock["min_score"]),
            grace_s=float(lock["grace_s"]),
            max_speed_m_s=float(lock["max_speed_m_s"]),
            alt_min_m=float(alt["min_m"]),
            alt_max_m=float(alt["max_m"]),
            alt_override_m=float(alt["override_m"]),
            origin_lat=float(origin["lat"]),
            origin_lon=float(origin["lon"]),
            origin_alt_m=float(origin["alt_m"]),
            rate_hz=float(out["rate_hz"]),
            sigma_m=float(out["sigma_m"]),
            show=bool(out["show"]),
            preview_port=int(out.get("preview_port") or 0),
            log_csv=str(out.get("log_csv") or ""),
        )


class HoldApp:
    def __init__(self, settings: Settings, lock_now: bool = False):
        self.s = settings
        self.lock_now = lock_now
        self.fx = focal_px(settings.width, settings.hfov_deg)
        self.fy = self.fx
        self.tracker = GroundLock(settings.template_px, settings.min_score)
        self.link: VehicleLink | None = None
        self.reset_counter = 0
        self._switch_high = False
        self._flt_ch: int | None = None
        self._flt_modes: list[int | None] = []
        self._latched_by_mode = False
        self._was_in_loiter = False
        self._rearm = False
        self._locked_at = 0.0
        self._loiter_ask_at = 0.0
        self._pilot_loiter: bool | None = None
        self._view_match = None
        self._last_good: tuple[float, float, float] | None = None
        self._grace_until = 0.0
        self._nag = 0.0
        self._alt_ready = False
        self._tex_stable = False
        self._tex_pending = False
        self._tex_since = 0.0
        self._log = None
        self._log_writer = None
        self._status_text = ""
        self._status_severity = 3
        self._status_repeat = False
        self._status_at = 0.0
        self._link_hb = 0.0
        self._idle_odom_at = 0.0

    def run(self) -> None:
        self.link = VehicleLink(
            self.s.port,
            self.s.baud,
            (self.s.origin_lat, self.s.origin_lon, self.s.origin_alt_m),
        )
        print(f"жду автопилот на {self.s.port}")
        self.link.connect()
        print(f"автопилот {self.link.target_system}")
        self.link.send_origin()
        problems = self.link.param_problems(self.link.read_required_params())
        if problems:
            print("параметры полётника не под этот режим:")
            for line in problems:
                print(f"  {line}")
            if any("не прочитан" in line for line in problems):
                print("полётник не ответил на эти имена. Если Mission Planner сейчас читает параметры, дождись окончания и запусти снова")
            else:
                print("залей ardupilot/hold_external_nav.param и перезагрузи полётник")
            self.link.close()
            raise SystemExit(2)

        if self.s.lock_on == "loiter":
            self._flt_ch, self._flt_modes = self.link.read_flight_modes()
            slots = [i + 1 for i, mode in enumerate(self._flt_modes) if mode == LOITER_MODE]
            if self._flt_ch and slots:
                print(f"захват при Loiter: канал режимов {self._flt_ch}, позиция {', '.join(map(str, slots))}")
            elif self._flt_ch and all(mode is not None for mode in self._flt_modes):
                print(f"на переключателе режимов (канал {self._flt_ch}) нет Loiter: поставь одну из FLTMODE1…6 = 5")
                self.link.send_text("NO LOITER ON SWITCH", mavutil.mavlink.MAV_SEVERITY_WARNING)
            else:
                print("позиции переключателя не прочитаны, захват по фактическому режиму Loiter")
                print("в полёте это не сработает: полётник не пустит в Loiter без точки")

        if self.s.log_csv:
            try:
                self._open_log()
            except OSError as exc:
                print(f"лог не открылся: {exc}")
                self._log = None
                self._log_writer = None

        period = 1.0 / self.s.rate_hz
        last_hb = 0.0
        last_print = 0.0
        last_control = 0.0
        seen_seq = -1
        north = east = score = 0.0
        quality = 0
        alt: float | None = None
        preview = None
        if self.s.preview_port:
            try:
                preview = PreviewServer(self.s.preview_port)
            except OSError as exc:
                print(f"картинка не открылась на порту {self.s.preview_port}: {exc}")
            else:
                print(f"картинка в браузере: http://адрес-платы:{preview.port}/")
        self._set_status("NO CAMERA", mavutil.mavlink.MAV_SEVERITY_ERROR, True)
        opener = None
        grabber = None
        next_open = 0.0
        camera_seen = False
        last_frame = time.monotonic()
        try:
            while True:
                now = time.monotonic()
                if grabber is None:
                    self._service_fc(now, idle=True)
                    if opener is None and now >= next_open:
                        print("открываю камеру")
                        opener = _CameraOpen(self.s.camera_source, self.s.width, self.s.height)
                        opener.start()
                    if opener is not None and opener.done:
                        if opener.cap is not None:
                            grabber = FrameGrabber(opener.cap, self.s.width, self.s.height)
                            camera_seen = False
                            last_frame = time.monotonic()
                            if self.s.lock_on == "loiter":
                                print("поток запущен. Захват включается переключателем Loiter")
                            else:
                                print("поток запущен. Захват — канал пульта или клавиша L в окне")
                            self._set_status("NO HOLD", mavutil.mavlink.MAV_SEVERITY_WARNING, False)
                        else:
                            print(opener.error)
                            next_open = now + 5.0
                        opener = None
                    time.sleep(0.05)
                    continue

                ok, frame, seq = grabber.latest()
                if not ok or frame is None or seq == seen_seq:
                    lost = now - last_frame > (3.0 if camera_seen else 8.0)
                    if lost:
                        if self.tracker.locked:
                            self._release_lock("NO CAMERA")
                        else:
                            self._set_status("NO CAMERA", mavutil.mavlink.MAV_SEVERITY_ERROR, True)
                        self._service_fc(now, idle=True)
                        if now - last_frame > 8.0:
                            grabber.close()
                            grabber = None
                            seen_seq = -1
                            camera_seen = False
                            next_open = now + 1.0
                    else:
                        self._pump_status(now)
                    time.sleep(0.02)
                    continue
                seen_seq = seq
                last_frame = now
                if not camera_seen or self._status_text == "NO CAMERA":
                    camera_seen = True
                    if not self.tracker.locked:
                        self._set_status("NO HOLD", mavutil.mavlink.MAV_SEVERITY_WARNING, False)
                frame_h, frame_w = frame.shape[:2]
                if frame_w != getattr(self, "_frame_w", 0):
                    self._frame_w = frame_w
                    self.fx = focal_px(frame_w, self.s.hfov_deg)
                    self.fy = self.fx
                    print(f"кадр {frame_w}x{frame_h}")
                now = time.monotonic()
                if now - last_control >= period:
                    last_control = now
                    if now - last_hb > 1.0:
                        self.link.send_heartbeat()
                        self.link.send_origin()
                        self.link.keep_streams()
                        last_hb = now

                    state = self.link.snapshot()
                    alt = self.s.alt_override_m if self.s.alt_override_m > 0 else state.alt_m
                    self._update_lock(state, alt, frame)
                    north, east, score, quality = self._measure(frame, alt, state)
                    down = 0.0 if alt is None else -alt
                    if self.tracker.locked:
                        self.link.send_odometry(
                            north,
                            east,
                            down,
                            state.roll,
                            state.pitch,
                            state.yaw,
                            quality,
                            self.reset_counter,
                            self.s.sigma_m,
                        )
                    else:
                        # Сообщение с качеством 0 держит драйвер живым для арминга
                        # и не попадает в фильтр: VISO_QUAL_MIN = 10.
                        self.link.send_odometry(
                            0.0, 0.0, down, state.roll, state.pitch, state.yaw, 0, self.reset_counter, self.s.sigma_m
                        )

                    self._write_log(state, alt, north, east, score, quality)
                    self._preview_lock(frame, alt, state)

                    self._pump_status(now)

                    if now - last_print > 1.0:
                        alt_text = "нет" if alt is None else f"{alt:.2f} м"
                        mode_text = _mode_name(state.custom_mode)
                        pilot_text = "Loiter" if self._pilot_loiter else ("другой" if self._pilot_loiter is False else "нет")
                        if self.tracker.locked:
                            cap = "да"
                        else:
                            cap = _READY_TEXT.get(self._status_text, "нет")
                        print(
                            f"захват={cap}  score={score:.2f}  "
                            f"N={north:.1f}  E={east:.1f}  h={alt_text}  q={quality}  "
                            f"пульт={pilot_text}  режим={mode_text}"
                        )
                        last_print = now

                    if self.s.show:
                        view = self._annotate(frame, alt, north, east, score, quality)
                        cv2.imshow("hold", view)
                        key = cv2.waitKey(1) & 0xFF
                        if key in (ord("q"), 27):
                            break
                        if key in (ord("l"), ord("L")):
                            self._toggle_lock(alt, state.yaw, frame)

                if preview is not None:
                    preview.publish(self._annotate(frame, alt, north, east, score, quality))
        finally:
            if grabber is not None:
                grabber.close()
            cv2.destroyAllWindows()
            if self._log is not None:
                self._log.close()
            self.link.close()

    def _update_lock(self, state, alt: float | None, frame) -> None:
        if self.s.lock_on == "channel":
            self._pilot_loiter = None
            self._update_channel(state.rc.get(self.s.lock_channel, 0), alt, state.yaw, frame)
            return
        self._update_loiter(state, alt, frame)

    def _update_channel(self, pwm: int, alt: float | None, yaw: float, frame) -> None:
        if self.lock_now and not self.tracker.locked:
            if self._try_lock(alt, yaw, frame):
                self.lock_now = False
            return
        if self.s.lock_channel <= 0:
            return
        if pwm >= self.s.pwm_on:
            self._switch_high = True
            if not self.tracker.locked:
                self._try_lock(alt, yaw, frame)
        elif self._switch_high and pwm <= self.s.pwm_off:
            self._switch_high = False
            self._release_lock()

    def _update_loiter(self, state, alt: float | None, frame) -> None:
        if self.lock_now and not self.tracker.locked:
            if self._try_lock(alt, state.yaw, frame):
                self.lock_now = False
            return
        switch = self._switch_selects_loiter(state)
        in_loiter = state.custom_mode == LOITER_MODE
        if switch is not None:
            self._pilot_loiter = switch
        elif state.custom_mode is not None:
            self._pilot_loiter = in_loiter

        switch_off = switch is False
        mode_off = self._was_in_loiter and state.custom_mode is not None and not in_loiter
        if self.tracker.locked and (switch_off or mode_off) and (self._latched_by_mode or self._was_in_loiter):
            self._latched_by_mode = False
            self._was_in_loiter = False
            # Полётник сам ушёл из Loiter, тумблер ещё на нём. Не включать захват,
            # пока тумблер не уйдёт и его не вернут.
            self._rearm = bool(mode_off and switch is True)
            self._release_lock()
            return

        if in_loiter:
            self._was_in_loiter = True

        if self._rearm:
            if switch_off:
                self._rearm = False
            return

        # Тумблер прочитан — захват по нему, режим ещё можно попросить.
        # Тумблер не прочитан — захват, когда полётник уже в Loiter, и снятие, когда вышел.
        if switch is True:
            pass
        elif switch is None and in_loiter:
            pass
        else:
            return
        if not self.tracker.locked and self._try_lock(alt, state.yaw, frame):
            self._latched_by_mode = True
            self._locked_at = time.monotonic()
        if self._latched_by_mode and self.tracker.locked and switch is True:
            self._ask_loiter(state)

    def _switch_selects_loiter(self, state) -> bool | None:
        # Полётник рассылает новое значение параметра всем каналам, когда его
        # меняют в Mission Planner, поэтому тумблер обновляется без перезапуска.
        if "FLTMODE_CH" in state.params:
            self._flt_ch = int(round(state.params["FLTMODE_CH"]))
        for i in range(6):
            name = f"FLTMODE{i + 1}"
            if name in state.params and i < len(self._flt_modes):
                self._flt_modes[i] = int(round(state.params[name]))
        if not self._flt_ch:
            return None
        slot = flight_mode_slot(state.rc.get(self._flt_ch, 0))
        if slot is None or not (0 <= slot < len(self._flt_modes)):
            return None
        mode = self._flt_modes[slot]
        if mode is None:
            return None
        return mode == LOITER_MODE

    def _ask_loiter(self, state) -> None:
        if state.custom_mode == LOITER_MODE:
            return
        now = time.monotonic()
        if now - self._locked_at < 0.5 or now - self._loiter_ask_at < 1.0:
            return
        self._loiter_ask_at = now
        self.link.send_loiter()
        print("включаю Loiter")

    def _toggle_lock(self, alt: float | None, yaw: float, frame) -> None:
        if self.tracker.locked:
            self._latched_by_mode = False
            self._was_in_loiter = False
            self._rearm = False
            self._release_lock()
        else:
            self._try_lock(alt, yaw, frame)

    def _set_status(self, text: str, severity: int, repeat: bool) -> None:
        if text == self._status_text and severity == self._status_severity and repeat == self._status_repeat:
            return
        if text != self._status_text:
            names = {
                "NO CAMERA": "камера не найдена",
                "NO HOLD": "удержания нет",
                "HOLD ON": "удержание есть",
                **_READY_TEXT,
            }
            print(names.get(text, text))
            self._status_at = 0.0
        self._status_text = text
        self._status_severity = severity
        self._status_repeat = repeat

    def _pump_status(self, now: float) -> None:
        if self.link is None or not self._status_text:
            return
        if self._status_at != 0.0 and not (self._status_repeat and now - self._status_at >= 5.0):
            return
        text = self._status_text
        if self._status_repeat:
            text = f"{text} {int(now) % 10000}"
        self.link.send_text(text, self._status_severity)
        self._status_at = now

    def _service_fc(self, now: float, idle: bool) -> None:
        self._pump_status(now)
        if self.link is None:
            return
        if now - self._link_hb > 1.0:
            self.link.send_heartbeat()
            self.link.send_origin()
            self.link.keep_streams()
            self._link_hb = now
        if idle and now - self._idle_odom_at >= 0.1:
            state = self.link.snapshot()
            alt = self.s.alt_override_m if self.s.alt_override_m > 0 else state.alt_m
            down = 0.0 if alt is None else -alt
            self.link.send_odometry(
                0.0, 0.0, down, state.roll, state.pitch, state.yaw, 0, self.reset_counter, self.s.sigma_m
            )
            self._idle_odom_at = now

    def _open_log(self) -> None:
        path = Path(self.s.log_csv)
        if path.parent.as_posix() not in ("", "."):
            path.parent.mkdir(parents=True, exist_ok=True)
        header_line = ",".join(_LOG_HEADER)
        if path.exists() and path.stat().st_size > 0:
            with path.open("r", encoding="utf-8") as old:
                first = old.readline().strip()
            if first != header_line:
                backup = path.with_name(path.stem + "-prev" + path.suffix)
                path.replace(backup)
                print(f"старый лог перенесён в {backup.name}")
        new_file = (not path.exists()) or path.stat().st_size == 0
        self._log = path.open("a", newline="", encoding="utf-8")
        self._log_writer = csv.writer(self._log)
        if new_file:
            self._log_writer.writerow(_LOG_HEADER)
            self._log.flush()
        print(f"лог: {path}")

    def _write_log(self, state, alt: float | None, north: float, east: float, score: float, quality: int) -> None:
        if self._log_writer is None:
            return
        match = self._view_match
        if match is not None and match.found:
            du = f"{match.du_px:.1f}"
            dv = f"{match.dv_px:.1f}"
        else:
            du = ""
            dv = ""
        dyaw = ""
        scale = ""
        if self.tracker.locked and self.tracker.yaw_lock_rad is not None:
            dyaw = f"{math.degrees(state.yaw - self.tracker.yaw_lock_rad):.1f}"
        if self.tracker.locked and self.tracker.alt_lock_m and alt and alt > 0:
            scale = f"{self.tracker.alt_lock_m / alt:.3f}"
        if self._pilot_loiter is True:
            switch = "Loiter"
        elif self._pilot_loiter is False:
            switch = "другой"
        else:
            switch = "нет"
        self._log_writer.writerow(
            [
                f"{time.time():.3f}",
                int(self.tracker.locked),
                f"{score:.3f}",
                f"{north:.2f}",
                f"{east:.2f}",
                "" if alt is None else f"{alt:.2f}",
                quality,
                _mode_name(state.custom_mode),
                switch,
                f"{math.degrees(state.roll):.1f}",
                f"{math.degrees(state.pitch):.1f}",
                f"{math.degrees(state.yaw):.1f}",
                dyaw,
                scale,
                du,
                dv,
            ]
        )
        self._log.flush()

    def _preview_lock(self, frame, alt: float | None, state) -> None:
        if self.tracker.locked:
            return
        if not self._alt_allows(alt):
            self._set_status("LOCK NO ALT", mavutil.mavlink.MAV_SEVERITY_WARNING, True)
            return
        if tilt_too_steep(state.roll, state.pitch):
            self._set_status("LOCK NO TILT", mavutil.mavlink.MAV_SEVERITY_WARNING, True)
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if not self._texture_stable(self.tracker.center_is_textured(gray)):
            self._set_status("LOCK NO TEX", mavutil.mavlink.MAV_SEVERITY_WARNING, True)
            return
        self._set_status("LOCK OK", mavutil.mavlink.MAV_SEVERITY_NOTICE, True)

    def _alt_allows(self, alt: float | None) -> bool:
        if alt is None:
            self._alt_ready = False
            return False
        if self._alt_ready:
            ok = (self.s.alt_min_m - 0.15) <= alt <= (self.s.alt_max_m + 0.15)
        else:
            ok = self.s.alt_min_m <= alt <= self.s.alt_max_m
        self._alt_ready = ok
        return ok

    def _texture_stable(self, textured: bool) -> bool:
        if textured == self._tex_stable:
            self._tex_pending = textured
            return self._tex_stable
        now = time.monotonic()
        if self._tex_pending != textured:
            self._tex_pending = textured
            self._tex_since = now
            return self._tex_stable
        if now - self._tex_since >= 0.4:
            self._tex_stable = textured
        return self._tex_stable

    def _release_lock(self, status: str = "NO HOLD") -> None:
        was_locked = self.tracker.locked
        self.tracker.clear()
        self._last_good = None
        self.reset_counter = (self.reset_counter + 1) & 0xFF
        if was_locked:
            print("захват снят")
        if status == "NO CAMERA":
            self._set_status(status, mavutil.mavlink.MAV_SEVERITY_ERROR, True)
        elif not was_locked:
            self._set_status(status, mavutil.mavlink.MAV_SEVERITY_WARNING, False)

    def _try_lock(self, alt: float | None, yaw: float, frame) -> bool:
        if alt is None or not (self.s.alt_min_m <= alt <= self.s.alt_max_m):
            now = time.monotonic()
            if now - self._nag > 2.0:
                print(f"нет захвата: высота {alt} вне {self.s.alt_min_m:.0f}…{self.s.alt_max_m:.0f} м")
                self._nag = now
            return False
        gray = self.tracker.prepare(frame)
        self.tracker.lock(gray, alt, yaw)
        self.reset_counter = (self.reset_counter + 1) & 0xFF
        self._last_good = (0.0, 0.0, time.monotonic())
        self._grace_until = time.monotonic() + self.s.grace_s
        print(f"точка захвачена, высота {alt:.2f} м, курс {math.degrees(yaw):.0f}°")
        self._set_status("HOLD ON", mavutil.mavlink.MAV_SEVERITY_NOTICE, False)
        return True

    def _annotate(self, frame, alt: float | None, north: float, east: float, score: float, quality: int):
        view = frame.copy()
        h, w = view.shape[:2]
        cx, cy = w // 2, h // 2
        cv2.arrowedLine(view, (cx, cy + 40), (cx, 18), (0, 220, 0), 2, tipLength=0.25)
        cv2.putText(view, "NOSE", (cx + 8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1)
        match = self._view_match
        if self.tracker.locked and match is not None and match.found:
            side = float(self.s.template_px)
            if self.tracker.alt_lock_m and alt and alt > 0:
                side *= self.tracker.alt_lock_m / alt
            box = int(round(max(16.0, min(side, w, h))))
            x = int(round(cx + match.du_px))
            y = int(round(cy + match.dv_px))
            cv2.rectangle(view, (x - box // 2, y - box // 2), (x + box // 2, y + box // 2), (0, 220, 0), 2)
            cv2.drawMarker(view, (x, y), (0, 220, 0), cv2.MARKER_CROSS, 16, 2)
            cv2.putText(view, f"lock {score:.2f} N {north:.1f} E {east:.1f} q {quality}", (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1)
        elif self.tracker.locked:
            cv2.putText(view, f"lost {score:.2f}", (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 220), 1)
        else:
            box = self.s.template_px
            cv2.rectangle(view, (cx - box // 2, cy - box // 2), (cx + box // 2, cy + box // 2), (0, 220, 255), 2)
            cv2.putText(view, "no lock", (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 255), 1)
        return view

    def _measure(self, frame, alt: float | None, state) -> tuple[float, float, float, int]:
        if not self.tracker.locked or alt is None:
            self._view_match = None
            return 0.0, 0.0, 0.0, 0
        if tilt_too_steep(state.roll, state.pitch):
            return self._grace(0.0)
        gray = self.tracker.prepare(frame)
        match = self.tracker.find(gray, alt, state.yaw)
        self._view_match = match
        if not match.found:
            return self._grace(match.score)
        north, east = image_to_ned(
            match.du_px,
            match.dv_px,
            alt,
            self.fx,
            self.fy,
            state.roll,
            state.pitch,
            state.yaw,
            math.radians(self.s.mount_yaw_deg),
        )
        now = time.monotonic()
        if self._last_good is not None:
            dt = max(1e-3, now - self._last_good[2])
            jump = math.hypot(north - self._last_good[0], east - self._last_good[1])
            if jump > self.s.max_speed_m_s * dt:
                return self._grace(match.score)
        self._last_good = (north, east, now)
        self._grace_until = now + self.s.grace_s
        span = max(1e-3, 1.0 - self.s.min_score)
        quality = int(round(10 + 90 * (match.score - self.s.min_score) / span))
        return north, east, match.score, max(10, min(100, quality))

    def _grace(self, score: float) -> tuple[float, float, float, int]:
        now = time.monotonic()
        if self._last_good is not None and now <= self._grace_until:
            return self._last_good[0], self._last_good[1], score, 10
        return 0.0, 0.0, score, 0


_READY_TEXT = {
    "LOCK OK": "возможен",
    "LOCK NO ALT": "невозможен: высота",
    "LOCK NO TILT": "невозможен: наклон",
    "LOCK NO TEX": "слабый: мало рисунка",
}


def _mode_name(mode: int | None) -> str:
    names = {0: "Stabilize", 1: "Acro", 2: "AltHold", 3: "Auto", 4: "Guided", 5: "Loiter", 6: "RTL", 9: "Land"}
    if mode is None:
        return "нет"
    return names.get(mode, str(mode))


class FrameGrabber:
    """Читает камеру без остановки и оставляет только последний кадр."""

    def __init__(self, cap, width: int, height: int):
        self._cap = cap
        self._width = width
        self._height = height
        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="camera", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                ok, frame = self._cap.read()
                if not ok or frame is None:
                    time.sleep(0.01)
                    continue
                frame = _fit_frame(frame, self._width, self._height)
                with self._lock:
                    self._frame = frame.copy()
                    self._seq += 1
        finally:
            try:
                self._cap.release()
            except Exception:
                pass

    def latest(self):
        with self._lock:
            if self._frame is None:
                return False, None, 0
            return True, self._frame, self._seq

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)


class PreviewServer:
    def __init__(self, port: int):
        self.port = port
        self._jpg = b""
        self._seq = 0
        self._cond = threading.Condition()
        self._httpd = ThreadingHTTPServer(("0.0.0.0", port), _preview_handler(self))
        self._httpd.daemon_threads = True
        threading.Thread(target=self._httpd.serve_forever, name="preview", daemon=True).start()

    def publish(self, frame) -> None:
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
        if not ok:
            return
        with self._cond:
            self._jpg = bytes(buf)
            self._seq += 1
            self._cond.notify_all()

    def wait_after(self, after: int, timeout: float = 2.0) -> tuple[int, bytes]:
        deadline = time.monotonic() + timeout
        with self._cond:
            while self._seq <= after:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cond.wait(timeout=remaining)
            return self._seq, self._jpg


def _preview_handler(server: PreviewServer):
    page = (
        "<!doctype html><meta charset=utf-8><title>hold</title>"
        "<body style='margin:0;background:#111;color:#ddd;font-family:sans-serif'>"
        "<img id=v style='max-width:100%;height:auto'>"
        "<p style='padding:8px'>Жёлтая рамка — участок, который будет захвачен. "
        "Зелёная — найденный участок. Стрелка NOSE — верх кадра, это нос.</p>"
        "<script>"
        "const img=document.getElementById('v');"
        "let seq=0, prev='';"
        "async function loop(){"
        "try{"
        "const r=await fetch('/frame.jpg?after='+seq,{cache:'no-store'});"
        "seq=Number(r.headers.get('X-Seq')||seq);"
        "const url=URL.createObjectURL(await r.blob());"
        "img.src=url;"
        "if(prev) URL.revokeObjectURL(prev);"
        "prev=url;"
        "}catch(e){await new Promise(s=>setTimeout(s,200));}"
        "loop();}"
        "loop();"
        "</script>"
    ).encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path.startswith("/frame.jpg"):
                self._frame()
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(page)))
            self.end_headers()
            self.wfile.write(page)

        def _frame(self) -> None:
            after = 0
            query = self.path.split("?", 1)[1] if "?" in self.path else ""
            for part in query.split("&"):
                if part.startswith("after="):
                    try:
                        after = int(part[6:])
                    except ValueError:
                        after = 0
            seq, jpg = server.wait_after(after)
            if not jpg:
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Seq", str(seq))
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)

        def log_message(self, fmt: str, *args) -> None:
            return

    return Handler


def _fit_frame(frame, max_w: int, max_h: int):
    """Вписать кадр в размер из конфига, не меняя пропорции."""
    height, width = frame.shape[:2]
    scale = min(max_w / width, max_h / height, 1.0)
    if scale > 0.99:
        return frame
    return cv2.resize(frame, (int(width * scale), int(height * scale)), interpolation=cv2.INTER_AREA)


class _CameraOpen(threading.Thread):
    """Открытие RTSP не должно останавливать сообщения в полётник."""

    def __init__(self, source, width: int, height: int):
        super().__init__(name="camera-open", daemon=True)
        self._source = source
        self._width = width
        self._height = height
        self.cap = None
        self.error: Exception | None = None
        self.done = False

    def run(self) -> None:
        try:
            self.cap = _open_camera(self._source, self._width, self._height)
        except Exception as exc:
            self.error = exc
        self.done = True


def _open_camera(source: str | int, width: int, height: int):
    if isinstance(source, str) and "://" in source:
        os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
            "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;500000|stimeout;3000000|rw_timeout;3000000"
        )
        cap = cv2.VideoCapture(source, cv2.CAP_FFMPEG)
    else:
        cap = cv2.VideoCapture(source)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise RuntimeError(f"камера не открылась: {source}")
    return cap
