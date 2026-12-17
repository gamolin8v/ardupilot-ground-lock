"""Связь с ArduPilot: ориентация, высота, пульт и сообщение ODOMETRY.

ArduPilot принимает ODOMETRY только в паре кадров
LOCAL_FRD (20) + BODY_FRD (12). Скорость в этом сообщении — в осях корпуса,
её поворачивает сам полётник. Горизонтальную скорость мы не отдаём:
источник скорости в параметрах выключен, точка берётся из положения.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field

from pymavlink import mavutil

from hold.geometry import euler_to_quat, pose_covariance

LOCAL_FRD = 20
BODY_FRD = 12

REQUIRED_PARAMS = {
    "VISO_TYPE": 1,
    "VISO_QUAL_MIN": 10,
    "EK3_SRC1_POSXY": 6,
    "EK3_SRC1_VELXY": 0,
    "EK3_SRC1_POSZ": 1,
    "EK3_SRC1_YAW": 1,
}


LOITER_MODE = 5


@dataclass
class VehicleState:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    alt_m: float | None = None
    rc: dict[int, int] = field(default_factory=dict)
    params: dict[str, float] = field(default_factory=dict)
    custom_mode: int | None = None
    connected: bool = False
    origin_set: bool = False


# Дольше этого без свежих ATTITUDE / GLOBAL_POSITION_INT / RC_CHANNELS данные
# считаются пропавшими: высота None, пульт пустой, захвата нет.
STALE_S = 1.5


class VehicleLink:
    def __init__(self, port: str, baud: int, origin: tuple[float, float, float]):
        self.port = port
        self.baud = baud
        self.origin = origin
        self.state = VehicleState()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.master = None
        self.target_system = 1
        self.target_component = 1
        self._att_t = 0.0
        self._alt_t = 0.0
        self._rc_t = 0.0
        self._streams_at = 0.0

    def connect(self, wait_s: float = 15.0) -> None:
        kwargs = {"source_system": 255, "source_component": 190}
        if _needs_baud(self.port):
            self.master = mavutil.mavlink_connection(self.port, baud=self.baud, **kwargs)
        else:
            self.master = mavutil.mavlink_connection(self.port, **kwargs)
        hb = self.master.wait_heartbeat(timeout=wait_s)
        if hb is None:
            raise TimeoutError(f"нет heartbeat от автопилота на {self.port}")
        self.target_system = self.master.target_system
        self.target_component = self.master.target_component
        self.state.connected = True
        self._request_streams()
        self._thread = threading.Thread(target=self._reader, name="mavlink", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self.master is not None:
            self.master.close()

    def keep_streams(self) -> None:
        """Полётник после перезагрузки забывает запрос потоков. Просим снова."""
        now = time.monotonic()
        stale = min(now - self._att_t, now - self._alt_t, now - self._rc_t) > STALE_S
        if (stale and now - self._streams_at > 2.0) or now - self._streams_at > 10.0:
            self._request_streams()

    def snapshot(self) -> VehicleState:
        now = time.monotonic()
        with self._lock:
            fresh = now - self._att_t <= STALE_S and now - self._alt_t <= STALE_S
            rc_fresh = now - self._rc_t <= STALE_S
            return VehicleState(
                roll=self.state.roll,
                pitch=self.state.pitch,
                yaw=self.state.yaw,
                alt_m=self.state.alt_m if fresh else None,
                rc=dict(self.state.rc) if rc_fresh else {},
                params=dict(self.state.params),
                custom_mode=self.state.custom_mode,
                connected=self.state.connected,
                origin_set=self.state.origin_set,
            )

    def read_required_params(self, timeout_s: float = 3.0) -> dict[str, float | None]:
        return self._read_params(list(REQUIRED_PARAMS), timeout_s)

    def read_flight_modes(self, timeout_s: float = 2.0) -> tuple[int | None, list[int | None]]:
        names = [f"FLTMODE{i}" for i in range(1, 7)]
        found = self._read_params(["FLTMODE_CH", *names], timeout_s)
        channel = found["FLTMODE_CH"]
        modes = [None if found[name] is None else int(round(found[name])) for name in names]
        return (None if channel is None else int(round(channel)), modes)

    def _read_params(self, names: list[str], timeout_s: float) -> dict[str, float | None]:
        found: dict[str, float | None] = {name: None for name in names}
        for _attempt in range(3):
            missing = [name for name in names if found[name] is None]
            if not missing:
                break
            for name in missing:
                self._param_request(name)
                deadline = time.monotonic() + timeout_s
                while time.monotonic() < deadline:
                    self._take_params(found)
                    if found[name] is not None:
                        break
                    time.sleep(0.05)
            self._take_params(found)
        return found

    def _take_params(self, found: dict[str, float | None]) -> None:
        with self._lock:
            for name in found:
                if found[name] is None and name in self.state.params:
                    found[name] = self.state.params[name]

    def param_problems(self, values: dict[str, float | None]) -> list[str]:
        problems = []
        for name, expected in REQUIRED_PARAMS.items():
            got = values.get(name)
            if got is None:
                problems.append(f"{name} не прочитан")
            elif abs(got - expected) > 1e-3:
                problems.append(f"{name}={got:g}, для этого режима нужно {expected:g}")
        return problems

    def send_origin(self) -> None:
        lat, lon, alt_m = self.origin
        usec = int(time.time() * 1_000_000)
        with self._lock:
            self.master.mav.set_gps_global_origin_send(
                self.target_system,
                int(lat * 1e7),
                int(lon * 1e7),
                int(alt_m * 1000),
                usec,
            )

    def send_loiter(self) -> None:
        with self._lock:
            self.master.mav.set_mode_send(
                self.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                LOITER_MODE,
            )

    def send_text(self, text: str, severity: int) -> None:
        # Латиница: Mission Planner часто читает эту строку как ASCII.
        # sysid полётника, но чужой component: тогда строка попадает в тот же
        # список, что и PreArm, и полётник не считает её своей же и не выбрасывает.
        payload = text.encode("ascii", "replace")[:50]
        with self._lock:
            mav = self.master.mav
            saved_sys, saved_comp = mav.srcSystem, mav.srcComponent
            mav.srcSystem = self.target_system
            mav.srcComponent = 191
            try:
                mav.statustext_send(int(severity), payload, 0, 0)
            except Exception as exc:
                if not getattr(self, "_text_failed", False):
                    print(f"сообщение в полётник не ушло: {exc}")
                    self._text_failed = True
            finally:
                mav.srcSystem = saved_sys
                mav.srcComponent = saved_comp

    def send_heartbeat(self) -> None:
        with self._lock:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
            )

    def send_odometry(
        self,
        north_m: float,
        east_m: float,
        down_m: float,
        roll: float,
        pitch: float,
        yaw: float,
        quality: int,
        reset_counter: int,
        sigma_m: float,
    ) -> None:
        quat = euler_to_quat(roll, pitch, yaw)
        cov = pose_covariance(sigma_m, 1.2)
        unused = [float("nan")] * 21
        quality = int(max(-1, min(100, quality)))
        with self._lock:
            self.master.mav.odometry_send(
                int(time.time() * 1_000_000),
                LOCAL_FRD,
                BODY_FRD,
                float(north_m),
                float(east_m),
                float(down_m),
                quat,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                cov,
                unused,
                reset_counter & 0xFF,
                0,
                quality,
            )

    def _param_request(self, name: str) -> None:
        with self._lock:
            self.master.mav.param_request_read_send(
                self.target_system,
                self.target_component,
                name.encode("utf-8"),
                -1,
            )

    def _request_streams(self) -> None:
        self._streams_at = time.monotonic()
        # ATTITUDE 30, GLOBAL_POSITION_INT 33, RC_CHANNELS 65.
        for msg_id, hz in ((30, 20), (33, 10), (65, 5)):
            with self._lock:
                self.master.mav.command_long_send(
                    self.target_system,
                    self.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    int(1_000_000 / hz),
                    0,
                    0,
                    0,
                    0,
                    0,
                )

    def _reader(self) -> None:
        while not self._stop.is_set():
            msg = self.master.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            kind = msg.get_type()
            with self._lock:
                if kind == "ATTITUDE":
                    self.state.roll = float(msg.roll)
                    self.state.pitch = float(msg.pitch)
                    self.state.yaw = float(msg.yaw)
                    self._att_t = time.monotonic()
                elif kind == "GLOBAL_POSITION_INT":
                    self.state.alt_m = float(msg.relative_alt) / 1000.0
                    self._alt_t = time.monotonic()
                elif kind == "RC_CHANNELS":
                    self._rc_t = time.monotonic()
                    for i in range(1, 19):
                        value = getattr(msg, f"chan{i}_raw", 0)
                        if value:
                            self.state.rc[i] = int(value)
                elif kind == "HEARTBEAT":
                    if msg.get_srcSystem() == self.target_system and int(msg.autopilot) != 8:
                        self.state.custom_mode = int(msg.custom_mode)
                elif kind == "PARAM_VALUE":
                    param_id = msg.param_id
                    if isinstance(param_id, bytes):
                        param_id = param_id.decode("ascii", errors="ignore")
                    param_name = str(param_id).split("\x00", 1)[0].strip()
                    if param_name:
                        self.state.params[param_name] = float(msg.param_value)
                elif kind == "GPS_GLOBAL_ORIGIN":
                    self.state.origin_set = True


def _needs_baud(port: str) -> bool:
    text = port.lower()
    if text.startswith(("udp:", "tcp:", "udpin:")):
        return False
    return True


def flight_mode_slot(pwm: int) -> int | None:
    """Позиция 0…5 переключателя режимов ArduPilot. None — канала нет."""
    if pwm < 900 or pwm > 2100:
        return None
    for slot, edge in enumerate((1231, 1361, 1491, 1621, 1750)):
        if pwm < edge:
            return slot
    return 5


def tilt_too_steep(roll: float, pitch: float, limit_rad: float = 0.6) -> bool:
    return abs(roll) > limit_rad or abs(pitch) > limit_rad or not math.isfinite(roll + pitch)
