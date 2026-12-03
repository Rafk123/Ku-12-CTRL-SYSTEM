# Для создания дочерних процессов
import subprocess

# Библиотеки ROS2 Jazzy
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# Основная математика
import math

# Период, через который происходит изменение скорости
UPDATE_PERIOD: float = 0.05 # 20 Гц

# Период поворотов
ROLL_PERIOD: float = 1.00

class TargetController(Node):
    def __init__(self) -> None:
        # Стандартная процедура создания publisher'а для задания скорости
        super().__init__("target_controller")
        self.publisher: rclpy.publisher.Publisher = self.create_publisher(Twist, "/model/techpod/cmd_vel", 10)
        self.timer: rclpy.timer.Timer = self.create_timer(UPDATE_PERIOD, self.timer_callback)

        # Время, необходимое для аналитического задания кривой движения
        self.t: float = 0.0

    def timer_callback(self) -> None:

        msg: Twist = Twist()
        msg.linear.x = 20.0
        roll_cos_angle = ROLL_PERIOD * self.t
        roll_angular_vel = -0.1 * math.cos(roll_cos_angle)
        roll_angle = -0.1 * math.sin(roll_cos_angle) / ROLL_PERIOD
        msg.angular.x = roll_angular_vel
        msg.angular.y = -0.3 * math.cos(roll_cos_angle) * math.sin(roll_angle)
        msg.angular.z = 0.3 * math.cos(roll_cos_angle) * math.cos(roll_angle)

        self.publisher.publish(msg)
        self.t += UPDATE_PERIOD

def main(args=None):
    # Процедура создания дочернего процесса
    bridge_cmd = [
        "ros2", "run", "ros_gz_bridge", "parameter_bridge",
        "/model/techpod/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"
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
