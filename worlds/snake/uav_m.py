from math import hypot, isfinite
from time import monotonic
import time
import numpy as np
from pymavlink import mavutil
from pymavlink.quaternion import QuaternionBase
from scipy.spatial.transform import Rotation
from gz.transport13 import Node
from threading import Lock
from gz.msgs10.vector3d_pb2 import Vector3d
# Добавлено
from guidance_head import GazeboListener


def _wrap_azimuth(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def angles_to_quaternion(azimuth, elevation):
    cy, sy = np.cos(azimuth / 2), np.sin(azimuth / 2)
    cp, sp = np.cos(elevation / 2), np.sin(elevation / 2)

    return np.array([
        cy * cp,
        -sy * sp,
        cy * sp,
        sy * cp
    ])


def world_to_frd(azimuth, zenith, roll, pitch, yaw):
    """
    azimuth, zenith — мировые углы Gazebo.
    roll, pitch, yaw — углы из ArduPilot ATTITUDE.

    Все углы в радианах.

    Возвращает кватернион направления в Body FRD
    в формате pymavlink [w, x, y, z].
    """

    # 1. Направление в глобальной системе Gazebo
    x_gz = np.sin(zenith) * np.cos(azimuth)
    y_gz = np.sin(zenith) * np.sin(azimuth)
    z_gz = np.cos(zenith)

    # 2. Gazebo ENU -> ArduPilot NED
    # gazeboXYZToNED: 180 0 90
    v_ned = np.array([y_gz, x_gz, -z_gz])

    # 3. Ориентация аппарата из ArduPilot
    # Body FRD -> NED
    rotation = Rotation.from_euler(
        'xyz', [roll, pitch, yaw]
    )

    # 4. ArduPilot NED -> Body FRD
    x, y, z = rotation.inv().apply(v_ned)

    # 5. Кратчайший поворот в Body FRD: ось носа/камеры [0, 0, -1] -> [x, y, z]
    # u · v = -z,  u × v = [y, -x, 0]
    if 1.0 - z > 1e-12:
        q = np.array([1.0 - z, y, -x, 0.0], dtype=float)
        q /= np.linalg.norm(q)
    else:
        # Цель строго сзади (180°): поворот на 180° по тангажу
        q = np.array([0.0, 0.0, 1.0, 0.0], dtype=float)

    # 6. Формат pymavlink [w, x, y, z]
    return q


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

        hb = receive("HEARTBEAT", timeout=10) # Изменено!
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
    # print("STARTED SENDING COMMAND")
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
    link.mav.set_attitude_target_send(int(now * 1000) & 0xFFFFFFFF, *copter["address"],
                                      7, target, 0, 0, 0, thrust)
    # print("COMMAND SENT")

    return None


def main():
    print("BEGINNING....")
    copter = init_copter()

    gazebo_listener = GazeboListener()
    try:
        while True:
            # print("WHILE CYCLE STARTED")
            azimuth, elevation, _, _ = gazebo_listener.get_data()
            if (azimuth, elevation) == (0.0, 0.0):
                continue
            att = copter["attitude"]
            roll = att.roll
            pitch = att.pitch
            yaw = att.yaw
            q = world_to_frd(azimuth, elevation, roll, pitch, yaw)
            # print("Everything before send - OK")
            send_command(copter, q, 0.7)

    finally:
        copter["link"].close()

if __name__ == "__main__":
    main()


