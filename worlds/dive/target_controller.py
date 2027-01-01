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
        self.pitch: float = 0.0
        self.state: str = "DIVE"
        self.leveling_vel: float = 0.0

        # Траектория описывается формулой dV/dt = w_thrust - g*sin(gamma) - k*V^2
        # Частное решение: V_p = V0 + delta_V*tanh(t / tau) при gamma = arcsin((w_thrust - k*V^2 - dV/dt) / g)
        # Параметры пикирования
        self.w_thrust: float = 2.0
        self.v_cruise: float = 25.0
        self.delta_v:  float = 25.0
        self.k:        float = self.w_thrust / (self.v_cruise * self.v_cruise)
        self.tau:      float = 5.0
        self.g:        float = 9.8

        # Параметры подъема
        self.pullup_ang_vel: float = np.pi / (2.5 * self.tau)

    def calc_lin_vel(self) -> tuple[float, float, float]:
        # Всегда вычисляются три параметра:
        # vel - линейная скорость
        # acc - тангенциальное ускорение
        # d_acc - производная тангенциального ускорения

        # Замечание: Не забыть поменять значение аргументов tanh при изменении интервалов фаз
        if self.t < self.tau:
            # Фаза пикирования
            vel = self.v_cruise + self.delta_v * np.tanh(self.t / self.tau)
            acc = self.delta_v / (self.tau * np.cosh(self.t / self.tau)**2)
            d_acc = (-2 * self.delta_v * np.tanh(self.t / self.tau)) / (self.tau**2 * np.cosh(self.t / self.tau)**2)

        elif self.tau <= self.t and self.t < 2 * self.tau:
            # Первая фаза выравнивания тангажа
            vel = self.v_cruise + self.delta_v * np.tanh(1)
            acc = 0
            d_acc = 0

        elif 2 * self.tau <= self.t and self.t < 3 * self.tau:
            # Фаза подъема
            vel = self.v_cruise - self.delta_v * np.tanh(self.t / self.tau - 3)
            acc = - self.delta_v / (self.tau * np.cosh(self.t / self.tau - 3)**2)
            d_acc = (2 * self.delta_v * np.tanh(self.t / self.tau - 3)) / (self.tau**2 * np.cosh(self.t / self.tau - 3)**2)

        else:
            # Вторая фаза выравнивания тангажа
            vel = self.v_cruise
            acc = 0
            d_acc = 0

        return vel, acc, d_acc

    def calc_ang_vel(self, vel: float, acc: float, d_acc: float, gamma: float) -> float:
        # Структура аналогична функции calc_lin_vel
        if self.t < self.tau:
            if self.state == "LEVEL2":
                self.state = "DIVE"

            # Получаем аналитический угол по тангажу
            sin_gamma = np.clip((self.w_thrust - self.k * vel**2 - acc) / self.g, -0.999, 0.999)
            analytic_gamma = np.arcsin(sin_gamma)

            # На основе неё и реального угла по тангажу вычисляется угловая скорость по тангажу
            pitch_err = analytic_gamma - gamma
            pitch_ang_vel = 1 / np.sqrt(1 - sin_gamma**2) * (-self.k / self.g * 2 * vel * acc - d_acc / self.g)
            pitch_ang_vel += 2.0 * pitch_err

        elif self.tau <= self.t and self.t < 2 * self.tau:
            if self.state == "DIVE":
                self.leveling_vel = -gamma / self.tau
                self.state = "LEVEL1"
            pitch_ang_vel = self.leveling_vel

        elif 2 * self.tau <= self.t and self.t < 3 * self.tau:
            if self.state == "LEVEL1":
                self.state = "PULLUP"
            pitch_ang_vel = self.pullup_ang_vel

        else:
            if self.state == "PULLUP":
                self.leveling_vel = -gamma / self.tau
                self.state = "LEVEL2"
            pitch_ang_vel = self.leveling_vel

        # Возвращаем угловую скорость по тангажу
        return pitch_ang_vel

    def step(self) -> None:
        with self.lock:
            # Сохраняем данные локально
            gamma = -self.pitch

        # Сперва получаем скорость, ускорение и производную ускорения прямо по курсу (Ось X)
        vel, acc, d_acc = self.calc_lin_vel()

        # Получаем угловую скорость по тангажу
        pitch_ang_vel = self.calc_ang_vel(vel, acc, d_acc, gamma)

        # Заполняем Protobuf-сообщение Twist
        msg = Twist()
        msg.linear.x = float(vel)
        msg.angular.y = float(-pitch_ang_vel)

        self.publisher.publish(msg)
        self.t += UPDATE_PERIOD

        # Обновляем время, так как движение периодично
        if self.t >= 4 * self.tau:
            self.t = 0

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
                _, pitch, _ = R.from_quat(q).as_euler("ZYX")

                with self.lock:
                    # Присваивание
                    self.pitch = pitch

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
