# Библиотеки gz.transport13
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.pose_v_pb2 import Pose_V

# Для потокобезопасности (защиты от гонки данных)
import threading

# Основная математика
import math

# Для работы с кватернионами
import numpy as np
from scipy.spatial.transform import Rotation as R

# Для задержек
import time

# Период управления
UPDATE_PERIOD: float = 0.02 # 50 Гц

# Период поворотов
TURN_FREQUENCY: float = 1.00

# Максимальная скорость по рысканию
MAX_YAW_RAD: float = 0.35

# Максимальный угол крена
MAX_ROLL_RAD: float = 0.1

class TargetController:
    def __init__(self) -> None:
        # Класс-мьютекс
        self.lock = threading.Lock()

        # Стандартная процедура вызова конструктора Node
        self.node = Node()

        # Публикация команд скорости напрямую в gazebo
        self.publisher = self.node.advertise("/model/techpod/cmd_vel", Twist)

        # Подписка напрямую на Pose_V
        self.node.subscribe(Pose_V, "/model/techpod/pose", self.pose_callback)

        # Время, необходимое для аналитического задания кривой движения
        self.t: float = 0.0

        # Текущее состояние цели
        self.roll: float = 0.0
        self.pitch: float = 0.0
        self.yaw: float = 0.0
        self.z: float | None = None
        self.target_z: float | None = None
        self.start_yaw: float | None = None

    def step(self) -> None:
        with self.lock:
            # Ждем, когда придет сообщение с подписки
            if self.z is None or self.target_z is None:
                return

            # Сохраняем данные локально
            start_yaw = self.start_yaw
            target_z = self.target_z
            z = self.z
            yaw, pitch, roll = self.yaw, self.pitch, self.roll

        # Считываем рыскание по траектории змейки
        yaw_angle = start_yaw + MAX_YAW_RAD * math.cos(TURN_FREQUENCY * self.t)
        yaw_err = math.atan2(math.sin(yaw_angle - yaw), math.cos(yaw_angle - yaw))
        yaw_ang_vel = -MAX_YAW_RAD * TURN_FREQUENCY * math.sin(TURN_FREQUENCY * self.t)
        yaw_ang_vel += 10.0 * yaw_err

        # Аналогично с креном
        roll_angle = MAX_ROLL_RAD * math.sin(TURN_FREQUENCY * self.t)
        roll_err = roll_angle - roll
        roll_ang_vel = MAX_ROLL_RAD * TURN_FREQUENCY * math.cos(TURN_FREQUENCY * self.t)
        roll_ang_vel += 10.0 * roll_err

        # Регулятор по тангажу
        z_err = target_z - z
        pitch_abs_fix = np.clip(-0.15 * z_err, -0.3, 0.3)
        pitch_rel_fix = 3.0 * (pitch_abs_fix - pitch)

        # Кинематические уравнения Эйлера (переход из мира в оси самолета)
        sin_g = math.sin(roll)
        cos_g = math.cos(roll)
        sin_t = math.sin(pitch)
        cos_t = math.cos(pitch)

        p = roll_ang_vel - yaw_ang_vel * sin_t
        q = pitch_rel_fix * cos_g + yaw_ang_vel * sin_g * cos_t
        r = -pitch_rel_fix * sin_g + yaw_ang_vel * cos_g * cos_t

        # Заполняем Protobuf-сообщение Twist
        msg = Twist()
        msg.linear.x = 2.0
        msg.angular.x = float(p)
        msg.angular.y = float(q)
        msg.angular.z = float(r)

        self.publisher.publish(msg)
        self.t += UPDATE_PERIOD

    def pose_callback(self, msg: Pose_V) -> None:

        for pose in msg.pose:
            if pose.name == "techpod":
                # Получаем кватернион
                q = [
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w
                ]

                # Переводим кватернион в углы (ZYX: Рыскание, Тангаж, Крен)
                yaw, pitch, roll = R.from_quat(q).as_euler("ZYX")

                # Получаем высоту
                z = pose.position.z

                with self.lock:
                    # Присваивание
                    self.yaw, self.pitch, self.roll = yaw, pitch, roll
                    self.z = z
                    # Запоминаем стартовые данные как стартовый эшелон
                    if self.target_z is None:
                        self.target_z = self.z
                    if self.start_yaw is None:
                        self.start_yaw = self.yaw

def main(args=None):
    # Создание экземпляра класса для отправки и получения данных
    controller = TargetController()
    try:
        # Циклические вызовы
        while True:
            start_time = time.monotonic()
            controller.step()
            # Компенсация времени выполнения расчетов для точных 50 Гц
            elapsed = time.monotonic() - start_time
            if elapsed < UPDATE_PERIOD:
                time.sleep(UPDATE_PERIOD - elapsed)
    except KeyboardInterrupt:
        print("Остановка контроллера.")

if __name__ == "__main__":
    main()
