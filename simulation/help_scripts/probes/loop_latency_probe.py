"""Замер пути «датчик → пилот → узел команд» на стенде. Пилот-заглушка шагом 20 Гц (как раннер):
на каждом шаге берёт последний замер дальномеров и шлёт команду с меткой шага в yaw_rate (тяга 0,
дрон стоит на полу). Пишет: возраст замера на шаге пилота, время от шага пилота до применённой
команды узла. Время — симуляции (/clock) и настенное."""
import sys, time, threading
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range, Imu
from std_msgs.msg import Bool, Float32MultiArray
rclpy.init(); n = Node("lat_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
now = lambda: n.get_clock().now().nanoseconds * 1e-9
st = {"ready": False, "tof": None, "h": None, "imu": None}; sent = {}; rows = []; lock = threading.Lock()
stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def on_tof(m): st["tof"] = (stamp(m), now(), time.monotonic())
def on_h(m): st["h"] = (stamp(m), now(), time.monotonic())
def on_imu(m): st["imu"] = (now(), time.monotonic())
arr = {"tof": [], "h": [], "imu": []}
n.create_subscription(LaserScan, "/worm/tof", lambda m: (on_tof(m), arr["tof"].append((stamp(m), now(), time.monotonic()))), 10)
n.create_subscription(Range, "/worm/height", lambda m: (on_h(m), arr["h"].append((stamp(m), now(), time.monotonic()))), 10)
n.create_subscription(Imu, "/mavros/imu/data", lambda m: (on_imu(m), arr["imu"].append((now(), time.monotonic()))), qos_profile_sensor_data)
n.create_subscription(Bool, "/worm/episode_ready", lambda m: st.update(ready=bool(m.data)), 10)
def on_applied(m):
    code = round(float(m.data[2]) * 1e4); t, w = now(), time.monotonic()
    with lock:
        if code in sent and "applied" not in sent[code]:
            sent[code]["applied"] = (t, w)
n.create_subscription(Float32MultiArray, "/worm/cmd_applied", on_applied, 50)
pub = n.create_publisher(Float32MultiArray, "/worm/cmd_attitude", 10)
k = {"i": 0}
def tick():
    if not st["ready"] or st["tof"] is None: return
    k["i"] += 1; i = k["i"]
    if i > 500: return
    t, w = now(), time.monotonic()
    with lock: sent[i] = {"pub": (t, w), "tof": st["tof"], "h": st["h"], "imu": st["imu"]}
    pub.publish(Float32MultiArray(data=[0.0, 0.0, i * 1e-4, 0.0]))
n.create_timer(0.05, tick)        # по времени симуляции
th = threading.Thread(target=lambda: rclpy.spin(n), daemon=True); th.start()
t_end = time.monotonic() + 120
while k["i"] <= 500 and time.monotonic() < t_end: time.sleep(0.2)
time.sleep(0.5)
import csv
with open(sys.argv[1], "w", newline="") as f:
    wr = csv.writer(f); wr.writerow(["i", "pub_sim", "pub_wall", "tof_stamp", "tof_arr_sim", "tof_arr_wall", "h_stamp", "h_arr_wall", "imu_arr_wall", "applied_sim", "applied_wall"])
    for i in sorted(sent):
        s = sent[i]; a = s.get("applied", (float("nan"),) * 2); h = s["h"] or (float("nan"),) * 3; im = s["imu"] or (float("nan"),) * 2
        wr.writerow([i, s["pub"][0], s["pub"][1], s["tof"][0], s["tof"][1], s["tof"][2], h[0], h[2], im[1], a[0], a[1]])
with open(sys.argv[1] + ".arr", "w") as f:
    for key, v in arr.items():
        for r in v: f.write(key + "," + ",".join(f"{x:.6f}" for x in r) + "\n")
print("готово", len(sent), flush=True); rclpy.shutdown()
