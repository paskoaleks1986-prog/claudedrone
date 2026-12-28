"""Ступенька наклона на мелкой сетке: истинный наклон из IMU Gazebo (до 1 кГц, время симуляции
из заголовка) и применённые команды узла (/worm/cmd_applied, время симуляции на приёме)."""
import sys, time, math, subprocess, threading
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32MultiArray
from gz.msgs10.imu_pb2 import IMU
from gz.transport13 import Node as GzNode
out = sys.argv[1]
topics = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=20).stdout.split()
imu_t = [t for t in topics if t.endswith("/imu_sensor/imu")]
print("топики IMU:", imu_t, flush=True)
fi = open(out + ".imu.csv", "w"); fi.write("t,roll,pitch,gx,gy,gz\n")
fc = open(out + ".cmd.csv", "w"); fc.write("t,roll,pitch,yaw_rate,thrust\n")
last = {"t": 0.0}
def on_imu(m):
    t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9; last["t"] = t
    q = m.orientation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
    fi.write(f"{t:.4f},{roll:.6f},{pitch:.6f},{m.angular_velocity.x:.5f},{m.angular_velocity.y:.5f},{m.angular_velocity.z:.5f}\n")
gz = GzNode(); assert gz.subscribe(IMU, imu_t[0], on_imu)
rclpy.init(); n = Node("step_logger", parameter_overrides=[Parameter("use_sim_time", value=True)])
def on_cmd(m):
    d = m.data
    fc.write(f"{last['t']:.4f},{d[0]:.6f},{d[1]:.6f},{d[2]:.6f},{d[3]:.6f}\n")
n.create_subscription(Float32MultiArray, "/worm/cmd_applied", on_cmd, 100)
try:
    rclpy.spin(n)
except BaseException:
    pass
fi.close(); fc.close()
