# Для общения с программой SITL с помощью MAVLink-пакетов
from pymavlink import mavutil
# Для удаления процессов
import os
import signal
# Для создания дочерних процессов
import subprocess
# Для задержек в разных местах
import time
# Для потокобезопасности
import threading

# gz.transport13 для подписки на топик столкновений
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts

# Для разноцветных логов
GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
RESET = "\033[0m"

class ContactListener:
    def __init__(self) -> None:
        # Аналог бинарного семафор факта столкновения
        self.intercepted = threading.Event()
        # Класс для подписки
        self.node = Node()
        # Непосредственно сама подписка на топик
        self.node.subscribe(
            Contacts,
            "/world/interceptor_world/model/interceptor/link/base_link/sensor/contact_sensor/contact",
            self.contact_callback
        )

    def contact_callback(self, msg: Contacts) -> None:
        for contact in msg.contact:
            col1 = contact.collision1.name
            col2 = contact.collision2.name

            if ("interceptor" in col1 and "techpod" in col2) or \
               ("techpod" in col1 and "interceptor" in col2):
                self.intercepted.set()
                break

def kill_proc_group(proc: subprocess.Popen, timeout: float = 3.0):
    try:
        # Мягкое удаление
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        # Вынужденное удаление
        print(f"{YELLOW}[MANAGER] WARN:{RESET} The process group with PGID {proc.pid} is forced to stop")
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except ProcessLookupError:
        # Процесс завершен
        pass

def main() -> None:

    worlds = [
        "/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/dive/interceptor_world.sdf",
        "/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/snake/interceptor_world.sdf"
    ]

    scenarios = [
        "/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/dive/target_controller.py",
        "/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/snake/target_controller.py"
    ]

    int_ctrl_path = "/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/snake/uav_m.py"

    # Команды для запуска процессов через subprocess
    gz_cmd = [
        "gz",
        "sim",
        "-v", "2", # Запуск с окном; уровень логирования в консоли - 2
        "-r"       # Запуск без паузы
    ]
    # Возможны ещё варианты ["gz", "sim", "-v", "4", "-r"] и ["gz", "sim", "-s", "-r"]
    # -s является флагом запуска без окна

    sim_vehicle_path = "/home/rafail/ardupilot/Tools/autotest/sim_vehicle.py"
    arducopter_cfg_path = "/home/rafail/ardupilot/ArduCopter/interceptor.parm"
    sitl_cmd = [
        sim_vehicle_path,                         # Путь до исполняемого файла
        "-v", "ArduCopter",                       # Тип аппарата - мультикоптер
        "-f", "gazebo-iris",                      # Конфигурация низкоскоростного квадрокоптера из родной директории
        "--model", "json",                        # Общение по UDP с JSON-пакетами
       f"--add-param-file={arducopter_cfg_path}", # Конфигурационный файл
        "--out=udp:127.0.0.1:14551",              # Открываем порт для системы управления
        "--out=udp:127.0.0.1:14552",              # Открываем порт для самого менеджера
        "--no-rebuild",                           # Запрет на пересборку бинарника
        "--mavproxy-args=--non-interactive",      # Запрет на запуск ввода mavproxy
    ]

    for world, scenario in zip(worlds, scenarios):
        # Пустая группа процессов, чтобы было удобно добавлять новые
        procs: list[subprocess.Popen] = []
        # Защита от некорректного удаления
        listener = None
        # Все запуски процессов внутри блока try, чтобы можно было прервать программу прямо в этот момент
        try:
            # Запуск Gazebo
            gz_proc = subprocess.Popen(gz_cmd + [world], start_new_session=True)
            procs.append(gz_proc)
            print(f"{GREEN}[MANAGER] INFO:{RESET} Waiting for the full launch of Gazebo...")
            time.sleep(3) # Примерно столько времени подтягивается gazebo с окном
            if gz_proc.poll() is None:
                print(f"{GREEN}[MANAGER] INFO:{RESET} Gazebo process with PID {gz_proc.pid} was started")
            else:
                print(f"{RED}[MANAGER] ERR:{RESET} Gazebo process was completed")
                raise SystemExit

            # Слушаем коллизии
            listener = ContactListener()

            # Запускаем ardupilot SITL
            sitl_proc = subprocess.Popen(
                sitl_cmd,
                stdin=subprocess.DEVNULL,
                # stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True
            )
            procs.append(sitl_proc)
            time.sleep(3) # Примерно столько времени подтягивается SITL
            if sitl_proc.poll() is None:
                print(f"{GREEN}[MANAGER] INFO:{RESET} SITL process with PID {sitl_proc.pid} was started")
            else:
                print(f"{RED}[MANAGER] ERR:{RESET} SITL process was completed with number {sitl_proc.poll()}")
                raise SystemExit

            # Запуск контроллера
            tgt_ctrl_proc = subprocess.Popen(["python3", "-u", scenario], start_new_session=True)
            procs.append(tgt_ctrl_proc)
            if tgt_ctrl_proc.poll() is None:
                print(f"{GREEN}[MANAGER] INFO:{RESET} Target controller process with PID {tgt_ctrl_proc.pid} was started")
            else:
                print(f"{RED}[MANAGER] ERR:{RESET} Target controller process was completed with number {tgt_ctrl_proc.poll()}")
                raise SystemExit

            # Запуск системы управления
            int_ctrl_proc = subprocess.Popen(["python3", "-u", int_ctrl_path], start_new_session=True)
            procs.append(int_ctrl_proc)
            if int_ctrl_proc.poll() is None:
                print(f"{GREEN}[MANAGER] INFO:{RESET} Guidance head process with PID {int_ctrl_proc.pid} was started")
            else:
                print(f"{RED}[MANAGER] ERR:{RESET} Guidance head process was completed with number {int_ctrl_proc.poll()}")
                raise SystemExit

            # Подключение к порту 5760 для общения с SITL-программой
            master = mavutil.mavlink_connection("udpin:127.0.0.1:14552")
            master.wait_heartbeat()
            print(f"{GREEN}[MANAGER] INFO:{RESET} Manager was connected to the port")

            time.sleep(10) # Ждем, когда все подгрузится
            print(f"{GREEN}[MANAGER] INFO:{RESET} Trying to arm...")
            master.arducopter_arm()
            master.motors_armed_wait()
            print(f"{GREEN}[MANAGER] INFO:{RESET} Interceptor was armed")

            # Пока все созданные процессы живы, ничего не происходит
            while all(p.poll() is None for p in procs):
                if listener.intercepted.is_set():
                    print(f"{GREEN}[MANAGER] INFO:{RESET} Target was intercepted")
                    break
                time.sleep(0.5)
            # Если померли, то произойдет процедура очищения в finally

        except KeyboardInterrupt:
            # Сразу переходим к finally при SIGINT
            pass

        finally:
            # Нужно для отписки от топика
            if listener is not None: del listener
            # Удаляем процессы
            for p in procs:
                if p.poll() is None:
                    kill_proc_group(p)

if __name__ == "__main__":
    main()
