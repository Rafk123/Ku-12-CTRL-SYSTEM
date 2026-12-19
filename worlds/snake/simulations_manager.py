# /world/interceptor_world/model/interceptor/link/base_link/sensor/contact_sensor/contact
# gz sim -s -r interceptor_world.sdf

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

def main() -> None:
    gz_cmd = ["gz", "sim", "-v", "2", "-r"] # ["gz", "sim", "-v", "4", "-r"] и ["gz", "sim", "-s", "-r"]
    worlds = ["/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/snake/interceptor_world.sdf"]
    scenarios = ["/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/snake/target_controller.py"]
    int_ctrl_path = "/home/rafail/gazebo_worlds/ku_12_ctrl/worlds/snake/uav_m.py" # uav_m(222).py

    for world in worlds:
        for scenario in scenarios:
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

                # Слушаем коллизии
                listener = ContactListener()

                # sitl_proc = subprocess.Popen(["/home/rafail/ardupilot/ArduCopter/sim_vehicle.py", "-v", "ArduCopter", "--debug", "-f", "gazebo-iris", --model json -C --add-param-file=interceptor.parm --console"])

                # Запуск контроллера
                tgt_ctrl_proc = subprocess.Popen(["python3", "-u", scenario], start_new_session=True)
                procs.append(tgt_ctrl_proc)
                if tgt_ctrl_proc.poll() is None:
                    print(f"{GREEN}[MANAGER] INFO:{RESET} Target controller process with PID {tgt_ctrl_proc.pid} was started")
                else:
                    print(f"{RED}[MANAGER] ERR:{RESET} Target controller process was completed with number {tgt_ctrl_proc.poll()}")

                # Запуск системы управления
                int_ctrl_proc = subprocess.Popen(["python3", "-u", int_ctrl_path], start_new_session=True)
                procs.append(int_ctrl_proc)
                if int_ctrl_proc.poll() is None:
                    print(f"{GREEN}[MANAGER] INFO:{RESET} Guidance head process with PID {int_ctrl_proc.pid} was started")
                else:
                    print(f"{RED}[MANAGER] ERR:{RESET} Guidance head process was completed with number {int_ctrl_proc.poll()}")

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
                # Пытаемся в течение ~5 секунд завершить все процессы мягко
                attempts = 0
                while any(p.poll() is None for p in procs) and attempts < 5:
                    for p in procs:
                        if p.poll() is None:
                            p.terminate()
                    time.sleep(1)
                    attempts += 1

                # Если ничего не получилось, убиваем их
                for p in procs:
                    if p.poll() is None:
                        print(f"{YELLOW}[MANAGER] WARN:{RESET} The process with PID {p.pid} is forced to stop")
                        p.kill()

if __name__ == "__main__":
    main()
