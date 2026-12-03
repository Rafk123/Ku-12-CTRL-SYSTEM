# Для создания дочерних процессов
import subprocess

# Библиотеки ROS2 Jazzy
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

# Основная математика
import numpy as np
# Завозим операции с кватернионами
from scipy.spatial.transform import Rotation as R

# Фокусное расстояние объектива ТГСН 35 мм
FOCAL_LENGTH: float = 0.035

# Угол прокачки гиростабилизированного подвеса
GIMBAL_ANGLE: float = 21.0

class GazeboListener(Node):
    def __init__(self) -> None:
        # Вызываем конструктор родительского класса
        super().__init__('gazebo_listener')

        # Времена моделей для синхронизации
        self.int_stamp: int = 0
        self.tgt_stamp: int = 0

        # Поля для сохранения нормированного вектора линии визирования в из предыдущего и нынешнего шага симуляции
        self.prev_los: np.ndarray = np.zeros(3)
        self.los:      np.ndarray = np.zeros(3)
        # То же самое, но в системе координат интерцептора
        self.los_body: np.ndarray = np.zeros(3)

        # Вектор смещения
        self.offset = np.zeros(2)

        # Время prev_los в наносекундах
        self.prev_time: int = 0

        # Величина разности времен между предыдущим и нынешним шагом симуляции в секундах
        self.dt: float = 0.02

        # Вектора геометрии в качестве полей для высокой скорости работы callback
        self.d_nose:  np.ndarray = np.array([0.0, 0.0, 0.215], dtype=np.float64)
        self.q_int:   np.ndarray = np.array([0, 0, 0, 1], dtype=np.float64)
        self.p_nose:  np.ndarray = np.zeros(3)

        # Векторы результата записываем в классе
        self.ang_vel: np.ndarray = np.zeros(3)

        # Подписка на топики позиций
        self.int_subscription = self.create_subscription(
            TFMessage,                         # Тип
            "/model/interceptor/pose",         # Путь до топика
            self.listener_callback,            # Наш callback для итераций
            10                                 # Глубина очереди (Если происходит временная задержка ноды, сообщения будут ждать своего часа в очереди)
        )
        self.tgt_subscription = self.create_subscription(
            TFMessage,
            "/model/techpod/pose",
            self.listener_callback,
            10
        )

    def listener_callback(self, msg: TFMessage) -> None:
        for transform in msg.transforms:

            if transform.child_frame_id == "interceptor":
                self.p_nose[:] = (transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z)
                self.q_int[:]  = (transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w)
                np.add(self.p_nose, R.from_quat(self.q_int).apply(self.d_nose), out=self.p_nose)
                self.int_stamp = transform.header.stamp.sec * 1_000_000_000 + transform.header.stamp.nanosec

            if transform.child_frame_id == "techpod":
                self.los[:] = (transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z)
                self.tgt_stamp = transform.header.stamp.sec * 1_000_000_000 + transform.header.stamp.nanosec

        if self.int_stamp - self.prev_time > 0 and self.int_stamp == self.tgt_stamp:
            self.calculate()

    def calculate(self) -> None:

        # Получение нынешнего вектора линии визирования и его нормировка с защитой от деления на ноль
        np.subtract(self.los, self.p_nose, out=self.los)
        length = np.linalg.norm(self.los)
        if length > 1e-9:
            np.divide(self.los, length, out=self.los)
        else:
            np.divide(self.los, 1e-9, out=self.los)

        # Переводим линию визирования из мировой СК в СК интерцептора
        self.los_body[:] = R.from_quat(self.q_int).inv().apply(self.los)

        # Проверка на потерю цели
        if (np.degrees(np.arccos(np.clip(self.los_body[2], -1.0, 1.0))) > GIMBAL_ANGLE):
            self.get_logger().warn(f"Срыв захвата: цель вышла за пределы прокачки ±{GIMBAL_ANGLE:.1f}°!")

        # Получаем вектор линейного смещения изображения цели на матрице от оптического центра кадра (+Проверка на ноль)
        if self.los_body[2] > 1e-3:
            self.offset[:] = (FOCAL_LENGTH * self.los_body[0] / self.los_body[2], FOCAL_LENGTH * self.los_body[1] / self.los_body[2])
            self.get_logger().info(f"Вектор смещения: {self.offset}")
        else:
            self.offset[:] = (FOCAL_LENGTH * 0.176, FOCAL_LENGTH * 0.176)
            self.get_logger().warn(f"Невозможно посчитать вектор смещения!")

        # Обновляем разность времени (Может быть меньше 50 Гц)
        self.dt = (self.int_stamp - self.prev_time) / 1_000_000_000

        # Получаем вектор угловой скорости линии визирования
        np.divide(np.cross(self.prev_los, self.los), self.dt, out=self.ang_vel)

        self.get_logger().info(f"Угловая скорость: {self.ang_vel}\n")

        # Обновляем prev_los и prev_time
        self.prev_los[:] = self.los
        self.prev_time = self.int_stamp

def main(args=None):
    # Запускаем дочерний процесс для создания моста
    bridge_cmd = [
        "ros2", "run", "ros_gz_bridge", "parameter_bridge",
        "/model/interceptor/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        "/model/techpod/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
    ]
    bridge_process: subprocess.Popen = subprocess.Popen(bridge_cmd)

    # Инициализация клиентской библиотеки ROS 2 (RCL — ROS Client Library)
    rclpy.init(args=args)
    # Подписываемся на топик
    node = GazeboListener()

    try:
        # Бесконечный блокирующий цикл while rclpy.ok():
        # Ждет пакет моста -> Приходит пакет и вызывается callback -> Обратно в начало
        # Первая итерация для инициализации поля prev_time (но это правда не решает проблему нулевого prev_los)
        rclpy.spin_once(node)

        if (node.int_stamp != 0):
            node.prev_time = node.int_stamp
            node.int_stamp = 0
        if (node.tgt_stamp != 0):
            node.prev_time = node.tgt_stamp
            node.tgt_stamp = 0

        rclpy.spin(node)
    except KeyboardInterrupt:
        # Обработка Ctrl+C -> SIGINT
        pass
    finally:
        # Произошел непридвиденный исключительный случай - завершаем работу

        # Явно закрываем подписки и отписывается от топиков в DDS
        node.destroy_node()
        # Закрываем сокеты DDS, останавливает внутренние потоки ROS 2
        rclpy.shutdown()
        # Убиваем дочерний процесс
        bridge_process.terminate()
        # Ждем завершения, чтобы не плодить зомби-процессы
        bridge_process.wait()

if __name__ == "__main__":
    main()
