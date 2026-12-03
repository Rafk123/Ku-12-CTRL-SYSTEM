from pymavlink import mavutil

link = mavutil.mavlink_connection("udpin:127.0.0.1:14550")
print("Жду HEARTBEAT на 127.0.0.1:14550…", flush=True)
msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=10)
if msg is None:
    print("За 10 секунд HEARTBEAT не пришёл")
else:
    print(f"HEARTBEAT получен: SYSID={msg.get_srcSystem()}, COMPID={msg.get_srcComponent()}")
link.close()