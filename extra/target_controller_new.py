# self.get_logger().info() - если надо прописать логгер, то вот он

# Для создания дочерних процессов
import subprocess

# Библиотеки ROS2 Jazzy
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

# Основная математика
import math

# Для работы с кватернионами
import numpy as np
from scipy.spatial.transform import Rotation as R

# Период управления
UPDATE_PERIOD: float = 0.02 # 50 Гц

# Период поворотов
TURN_FREQUENCY: float = 1.00

# Максимальная скорость по рысканию
MAX_YAW_RAD: float = 0.35

# Максимальный угол крена
MAX_ROLL_RAD: float = 0.1

class TargetController(Node):
    def __init__(self) -> None:
        # Стандартная процедура вызова конструктора родительского класса
        super().__init__("target_controller")

        # Публикация уоманд скорости: rclpy.publisher.Publisher
        self.publisher = self.create_publisher(Twist, "/model/techpod/cmd_vel", 10)

        # Подписка на положение цели: rclpy.subscription.Subscription
        self.subscribtion = self.create_subscription(
            TFMessage,
            "/model/techpod/pose",
            self.pose_callback,
            10
        )

        # Создание таймера (Частота вызова колбэков): rclpy.timer.Timer
        self.timer = self.create_timer(UPDATE_PERIOD, self.timer_callback)

        # Время, необходимое для аналитического задания кривой движения
        self.t: float = 0.0

        # Текущее состояние цели
        self.roll: float = 0.0
        self.pitch: float = 0.0
        self.yaw: float = 0.0
        self.z: float | None = None
        self.target_z: float | None = None
        self.start_yaw: float | None = None

    def timer_callback(self) -> None:
        # Ждем, когда придет сообщение с подписки
        if self.z is None or self.target_z is None:
            return

        # Считываем рыскание по траектории змейки
        yaw_angle = self.start_yaw + MAX_YAW_RAD * math.cos(TURN_FREQUENCY * self.t)
        yaw_err = math.atan2(math.sin(yaw_angle - self.yaw), math.cos(yaw_angle - self.yaw))
        yaw_ang_vel = -MAX_YAW_RAD * TURN_FREQUENCY * math.sin(TURN_FREQUENCY * self.t)
        yaw_ang_vel += 10.0 * yaw_err

        # Аналогично с креном
        roll_angle = MAX_ROLL_RAD * math.sin(TURN_FREQUENCY * self.t)
        roll_err = roll_angle - self.roll
        roll_ang_vel = MAX_ROLL_RAD * TURN_FREQUENCY * math.cos(TURN_FREQUENCY * self.t)
        roll_ang_vel += 10.0 * roll_err

        # Регулятор по тангажу
        z_err = self.target_z - self.z
        pitch_abs_fix = np.clip(-0.15 * z_err, -0.3, 0.3)
        pitch_rel_fix = 3.0 * (pitch_abs_fix - self.pitch)

        # Кинематические уравнения Эйлера (переход из мира в оси самолета)
        sin_g = math.sin(self.roll)
        cos_g = math.cos(self.roll)
        sin_t = math.sin(self.pitch)
        cos_t = math.cos(self.pitch)

        p = roll_ang_vel - yaw_ang_vel * sin_t
        q = pitch_rel_fix * cos_g + yaw_ang_vel * sin_g * cos_t
        r = -pitch_rel_fix * sin_g + yaw_ang_vel * cos_g * cos_t

        msg = Twist()
        msg.linear.x = 20.0
        msg.angular.x = float(p)
        msg.angular.y = float(q)
        msg.angular.z = float(r)

        self.publisher.publish(msg)
        self.t += UPDATE_PERIOD

    def pose_callback(self, msg: TFMessage) -> None:

        for transform in msg.transforms:
            if transform.child_frame_id == "techpod":
                # Получаем высоту
                self.z = transform.transform.translation.z
                # Запоминаем стартовую высоту как стартовый эшелон
                if self.target_z is None:
                    self.target_z = self.z
                # Получаем кватернион
                q = [
                    transform.transform.rotation.x,
                    transform.transform.rotation.y,
                    transform.transform.rotation.z,
                    transform.transform.rotation.w
                ]
                # Переводим кватернион в углы (ZYX: Рыскание, Тангаж, Крен)
                self.yaw, self.pitch, self.roll = R.from_quat(q).as_euler("ZYX")

                if self.start_yaw is None:
                    self.start_yaw = self.yaw

def main(args=None):
    # Процедура создания дочернего процесса
    bridge_cmd = [
        "ros2", "run", "ros_gz_bridge", "parameter_bridge",
        "/model/techpod/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/model/techpod/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
    ]
    bridge_process: subprocess.Popen = subprocess.Popen(bridge_cmd)

    # Инициализация библиотеки
    rclpy.init()
    # Подписка как publisher
    node = TargetController()

    try:
        # Циклические вызовы timer_callback
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Очистка
        node.destroy_node()
        rclpy.shutdown()
        bridge_process.terminate()
        bridge_process.wait()

if __name__ == "__main__":
    main()
