from math import hypot, isfinite
from math import degrees
from time import monotonic
import time
import numpy as np
from pymavlink import mavutil
from pymavlink.quaternion import QuaternionBase
from gz.transport13 import Node
from threading import Lock
from gz.msgs10.vector3d_pb2 import Vector3d
# Добавлено
from guidance_head import GazeboListener


def _wrap_azimuth(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class CVKalmanFRD:

    def __init__(
        self,
        azimuth_sigma=np.deg2rad(1.0),
        elevation_sigma=np.deg2rad(1.0),
        angular_acceleration_sigma=np.deg2rad(10.0),
        initial_rate_sigma=np.deg2rad(30.0),
    ):

        scales = np.array([azimuth_sigma, elevation_sigma,
                           angular_acceleration_sigma, initial_rate_sigma])
        if not np.isfinite(scales).all() or (scales[:2] <= 0).any() or (scales[2:] < 0).any():
            raise ValueError("Проверить стандартные отклонения")
        self.R = np.diag(scales[:2] ** 2)
        self.angular_acceleration_sigma = angular_acceleration_sigma
        self.initial_rate_sigma = initial_rate_sigma
        self.x = None
        self.P = None
        self.last_time = None
        print("CALMAN FILTER INITIALIZED")

    def update(self, azimuth, elevation, timestamp=None):
        print("CALMAN FILTER UPDATING")
        now = time.monotonic() if timestamp is None else float(timestamp)
        if not np.isfinite([azimuth, elevation, now]).all():
            raise ValueError("Углы и время должны быть конечными числами")
        if abs(elevation) >= np.pi / 2:
            raise ValueError("Для этой модели угол высоты должен быть строго между -π/2 и π/2")
        z = np.array([_wrap_azimuth(azimuth), elevation])

        if self.x is None:
            self.x = np.r_[z, 0.0, 0.0]
            self.P = np.diag([*self.R.diagonal(), self.initial_rate_sigma**2,
                              self.initial_rate_sigma**2])
        else:
            dt = now - self.last_time
            if dt <= 0:
                raise ValueError("Время измерения должно возрастать")

            I = np.eye(2)
            F = np.eye(4)
            F[:2, 2:] = dt * I
            G = np.vstack((0.5 * dt**2 * I, dt * I))
            Q = self.angular_acceleration_sigma**2 * (G @ G.T)
            x_pred = F @ self.x
            P_pred = F @ self.P @ F.T + Q

            H = np.hstack((I, np.zeros((2, 2))))
            innovation = z - H @ x_pred
            innovation[0] = _wrap_azimuth(innovation[0])
            S = H @ P_pred @ H.T + self.R
            K = np.linalg.solve(S, H @ P_pred).T

            self.x = x_pred + K @ innovation
            self.x[0] = _wrap_azimuth(self.x[0])
            A = np.eye(4) - K @ H
            self.P = A @ P_pred @ A.T + K @ self.R @ K.T
            self.P = (self.P + self.P.T) / 2

        self.last_time = now
        print("CALMAN FILTER UPDATED")
        return self.x.copy()

    @property
    def direction_frd(self):
        if self.x is None:
            raise RuntimeError("Фильтр ещё не получил измерение")
        az, el = self.x[:2]
        return np.array([np.cos(el) * np.cos(az),
                         np.cos(el) * np.sin(az),
                         -np.sin(el)])

    @staticmethod
    def angles_to_quaternion(azimuth, elevation):
        cy, sy = np.cos(azimuth / 2), np.sin(azimuth / 2)
        cp, sp = np.cos(elevation / 2), np.sin(elevation / 2)
        return np.array([cy * cp, -sy * sp, cy * sp, sy * cp])


def _source(msg):
    return msg.get_srcSystem(), msg.get_srcComponent()


def init_copter(connection="udpin:127.0.0.1:14551", *, baud=115200, target_system=1):
    print("STARTING COPTER INITIALIZATION")
    mav = mavutil.mavlink
    address = (target_system, mav.MAV_COMP_ID_AUTOPILOT1)
    link = mavutil.mavlink_connection(
        connection, baud=baud, source_system=245, source_component=mav.MAV_COMP_ID_ONBOARD_COMPUTER
    )
    print("MAVLINK CONNECTION 1ST")
    try:
        def receive(kind, timeout=4, **fields):
            end = monotonic() + timeout
            while (left := end - monotonic()) > 0:
                msg = link.recv_match(type=kind, blocking=True, timeout=left)
                if msg is None:
                    break
                if kind == "HEARTBEAT":
                    print("Получен HEARTBEAT от", _source(msg), "ожидаем", address, flush=True)
                if _source(msg) == address and all(getattr(msg, k) == v for k, v in fields.items()):
                    return msg
            raise TimeoutError(f"Нет ответа {kind} от SYSID {target_system}.")

        hb = receive("HEARTBEAT", timeout=60) # Изменено!
        print("MAVLINK: HB recieved")
        mode = (mavutil.mode_mapping_byname(hb.type) or {}).get("GUIDED_NOGPS")
        if mode is None or hb.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA:
            raise RuntimeError("Нужен ArduCopter с режимом GUIDED_NOGPS.")

        link.mav.param_request_read_send(*address, b"GUID_OPTIONS", -1)
        param = receive("PARAM_VALUE", param_id="GUID_OPTIONS")
        options = int(param.param_value) | 8
        if options != param.param_value:
            link.mav.param_set_send(*address, b"GUID_OPTIONS", options, param.param_type)
            receive("PARAM_VALUE", param_id="GUID_OPTIONS", param_value=options)

        if hb.custom_mode != mode:
            link.mav.set_mode_send(target_system, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
        receive("HEARTBEAT", custom_mode=mode)
        last_heartbeat = monotonic()

        link.mav.command_long_send(*address, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                   mav.MAVLINK_MSG_ID_ATTITUDE, 50_000, 0, 0, 0, 0, 0)
        att = receive("ATTITUDE")
        print("COPTER INITIALIZED")
        return {
            "link": link,
            "address": address,
            "mode": mode,
            "attitude": att,
            "last_attitude": monotonic(),
            "last_heartbeat": last_heartbeat,
        }

    except BaseException:
        link.close()
        raise


def send_command(copter, q_body, thrust):
    print("STARTED SENDING COMMAND")
    link = copter["link"]
    if not 0 <= thrust <= 1:
        raise ValueError("Нужна тяга от 0 до 1.")
    q_body = tuple(q_body)
    norm = hypot(*q_body)
    if len(q_body) != 4 or not isfinite(norm) or norm == 0:
        raise ValueError("Нужен конечный ненулевой кватернион из четырёх чисел.")

    while (msg := link.recv_match(type=["HEARTBEAT", "ATTITUDE"], blocking=False)) is not None:
        if _source(msg) != copter["address"]:
            continue
        if msg.get_type() == "ATTITUDE":
            copter["attitude"] = msg
            copter["last_attitude"] = monotonic()
        else:
            if msg.custom_mode != copter["mode"]:
                raise RuntimeError("Коптер вышел из GUIDED_NOGPS.")
            copter["last_heartbeat"] = monotonic()

    now = monotonic()
    if now - copter["last_heartbeat"] > 4 or now - copter["last_attitude"] > 1:
        raise TimeoutError("Нет свежей телеметрии ArduCopter.")
    delta = QuaternionBase([v / norm for v in q_body])
    att = copter["attitude"]
    target = (QuaternionBase([att.roll, att.pitch, att.yaw]) * delta).q
    if not all(map(isfinite, target)):
        raise ValueError("Некорректная ориентация от автопилота.")

    roll_cmd, pitch_cmd, yaw_cmd = QuaternionBase(target).euler
    print(
        f"цель: крен={degrees(roll_cmd):.1f}°, тангаж={degrees(pitch_cmd):.1f}°, "
        f"курс={degrees(yaw_cmd):.1f}° | "
        f"факт: крен={degrees(att.roll):.1f}°, тангаж={degrees(att.pitch):.1f}°, "
        f"курс={degrees(att.yaw):.1f}°"
    )

    link.mav.set_attitude_target_send(int(now * 1000) & 0xFFFFFFFF, *copter["address"],
                                      7, target, 0, 0, 0, thrust)
    print("COMMAND SENT")

    return None


def main():
    print("BEGINNING....")
    kf = CVKalmanFRD()
    copter = init_copter()

    gazebo_listener = GazeboListener()
    time.sleep(0.2)
    try:
        while True:
            print("WHILE CYCLE STARTED")
            azimuth, elevation, _, _ = gazebo_listener.get_data()
            elevation = np.pi / 2 - elevation
            az, el, _, _ = kf.update(azimuth, elevation)
            print(f"azimut: {az * 180 / np.pi}, zenith: {el * 180 / np.pi}")
            q = kf.angles_to_quaternion(az, el)
            print("Everything before send - OK")
            send_command(copter, q, 0.5)

    finally:
        copter["link"].close()

if __name__ == "__main__":
    main()


