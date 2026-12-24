# Для потокобезопасности (защита от гонки данных)
import threading

# Библиотеки gz.transport13
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V

# Основная математика
import numpy as np
# Завозим операции с кватернионами
from scipy.spatial.transform import Rotation as rot

# Для создания задержек по времени периода отправки данных
import time

# Угол прокачки гиростабилизированного подвеса
GIMBAL_ANGLE: float = 21.0 * np.pi / 180.0

# Для разноцветных логов
GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
RESET = "\033[0m"

class GazeboListener:
    def __init__(self) -> None:
        # Класс-мьютекс
        self.lock = threading.Lock()

        # Создаем экземпляр класса Node для отправки и получения данных
        self.node = Node()

        # Времена моделей для синхронизации
        self.int_stamp: int = 0
        self.tgt_stamp: int = 0
        # Время prev_los в наносекундах
        self.prev_time: int = 0
        # Флаг инициализации prev_time
        self.initialized: bool = False

        # Поля для сохранения нормированного вектора линии визирования в из предыдущего и нынешнего шага симуляции в мировой СК
        self.prev_los: np.ndarray = np.zeros(3)
        self.los:      np.ndarray = np.zeros(3)
        # Этот для сохранения вектора линии визирования в СК интерцептора
        self.los_body: np.ndarray = np.zeros(3)

        # Векторы геометрии в качестве полей для высокой скорости работы callback
        self.d_nose: np.ndarray = np.array([0.0, 0.0, 0.215], dtype=np.float64)
        self.q_int:  np.ndarray = np.array([0, 0, 0, 1], dtype=np.float64)
        self.p_nose: np.ndarray = np.zeros(3)
        self.p_tgt:  np.ndarray = np.zeros(3)

        # Векторы результата записываем в классе
        self.azimut_angle:   float = 0
        self.zenith_angle:   float = 0
        self.azimut_ang_vel: float = 0
        self.zenith_ang_vel: float = 0

        # Флаг, подтверждающий потерю цели
        self.target_lost: bool = False

        # Подписка на топики позиций
        self.node.subscribe(Pose_V, "/model/interceptor/pose", self.listener_callback)
        self.node.subscribe(Pose_V, "/model/techpod/pose", self.listener_callback)

        print(f"{GREEN}[GUIDANCE_HEAD] INFO:{RESET} gazebo_listener инициализирован.")

    def listener_callback(self, msg: Pose_V) -> None:
        # В gz.transport13 колбэки запускаются параллельно, поэтому необходима защита данных
        with self.lock:
            for pose in msg.pose:
                stamp_ns = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nsec

                if pose.name == "interceptor":
                    self.p_nose[:] = (pose.position.x, pose.position.y, pose.position.z)
                    self.q_int[:]  = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
                    np.add(self.p_nose, rot.from_quat(self.q_int).apply(self.d_nose), out=self.p_nose)
                    self.int_stamp = stamp_ns

                elif pose.name == "techpod":
                    self.p_tgt[:] = (pose.position.x, pose.position.y, pose.position.z)
                    self.tgt_stamp = stamp_ns

            # Проверка на синхронизацию пакетов
            if self.int_stamp > 0 and self.int_stamp == self.tgt_stamp:
                if not self.initialized:
                    self.prev_time = self.int_stamp
                    np.subtract(self.p_tgt, self.p_nose, out=self.prev_los)
                    # self.prev_los[:] = rot.from_quat(self.q_int).inv().apply(self.prev_los)
                    self.initialized = True

                elif self.int_stamp - self.prev_time > 0:
                    self.calculate()

    def calculate(self) -> None:

        # Получение нынешнего вектора линии визирования в мировой СК
        np.subtract(self.p_tgt, self.p_nose, out=self.los)

        # Переводим линию визирования из мировой СК в СК интерцептора
        # self.los[:] = rot.from_quat(self.q_int).inv().apply(self.los)
        self.los_body[:] = rot.from_quat(self.q_int).inv().apply(self.los)

        # Проекции вектора prev_los на оси СК интерцептора + Защита от нуля
        x = self.prev_los[0] if np.abs(self.prev_los[0]) > 1e-9 else (1e-9 if self.prev_los[0] > 0 else -1e-9)
        y = self.prev_los[1] if np.abs(self.prev_los[1]) > 1e-9 else (1e-9 if self.prev_los[1] > 0 else -1e-9)
        z = self.prev_los[2] if np.abs(self.prev_los[2]) > 1e-9 else (1e-9 if self.prev_los[2] > 0 else -1e-9)

        # Обновляем разность времени (Может быть меньше 50 Гц)
        dt = (self.int_stamp - self.prev_time) / 1_000_000_000

        # Проекции вектора производной los на оси СК интерцептора
        vel_x = (self.los[0] - self.prev_los[0]) / dt
        vel_y = (self.los[1] - self.prev_los[1]) / dt
        vel_z = (self.los[2] - self.prev_los[2]) / dt

        # Радиус вектор и его производная
        R = np.sqrt(x * x + y * y + z * z)
        vel_R = (vel_x * x + vel_y * y + vel_z * z) / R

        # Проекция радиус вектора на плоскость XY
        r = np.sqrt(x * x + y * y)

        # Получаем азимутальный угол
        az = np.arctan2(y, x)
        self.azimut_angle = az if az >= 0 else az + 2 * np.pi

        # Получаем зенитный угол
        self.zenith_angle = np.arctan2(r, z)

        # Получаем азимутальную угловую скорость
        self.azimut_ang_vel = (x * vel_y - vel_x * y) / (r * r)

        # Получаем зенитную угловую скорость
        self.zenith_ang_vel = (z * vel_R - vel_z * R) / (R * r)

        length = np.linalg.norm(self.los_body)

        # Обновляем флаг срыва захвата (внутри уже захваченного self.lock)
        if length > 1e-9:
            gimbal_err = np.arccos(np.clip(self.los_body[2] / length, -1.0, 1.0))
            self.target_lost = bool(gimbal_err > GIMBAL_ANGLE)
        else:
            self.target_lost = True

        # Обновляем prev_los и prev_time
        self.prev_los[:] = self.los
        self.prev_time = self.int_stamp

    def get_data(self) -> tuple[float, float, float, float]:
        # Даем системе управления данные ИК головки
        with self.lock:
            # print(f"{GREEN}[GUIDANCE_HEAD] INFO:{RESET} Азимутальный угол: {self.azimut_angle}, Зенитный угол: {self.zenith_angle}")
            # print(f"{GREEN}[GUIDANCE_HEAD] INFO:{RESET} Азимутальная скорость: {self.azimut_ang_vel}, Зенитная скорость: {self.zenith_ang_vel}\n")
            return (
                float(self.azimut_angle),
                float(self.zenith_angle),
                float(self.azimut_ang_vel),
                float(self.zenith_ang_vel)
            )

    def is_target_lost(self) -> bool:
        # Просто передаем соответствующий флаг
        with self.lock:
            return self.target_lost

def main(args=None):
    # Вызываем конструктор класса получения данных
    gazebo_listener = GazeboListener()

    try:
        # gz.transport13 работает в фоновых потоках, главный поток просто ждет Ctrl+C
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        # Обработка Ctrl+C -> SIGINT
        print(f"{GREEN}[GUIDANCE_HEAD] INFO:{RESET} ИК ГСН завершает работу.")

if __name__ == "__main__":
    main()
