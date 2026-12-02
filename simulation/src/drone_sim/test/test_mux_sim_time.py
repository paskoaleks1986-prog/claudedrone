"""Интеграционный тест mux на времени симуляции (WORM1 B1-6 п.2): таймаут команды
считается по /clock, а не по настенным часам.

Настоящий узел с use_sim_time:=true, настоящий обмен по DDS (изолированный домен,
см. conftest), /clock подаём сами. Стенд (gz/SITL) не нужен.
"""
from __future__ import annotations

import time

import pytest
from geometry_msgs.msg import Twist
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

from drone_sim.vel_setpoint_mux import VelSetpointMux

S = 1_000_000_000


class Rig:
    def __init__(self, mux: VelSetpointMux) -> None:
        self.mux = mux
        self.io = Node("mux_sim_time_rig")
        self.clock_pub = self.io.create_publisher(Clock, "/clock", 10)
        self.cmd_pub = self.io.create_publisher(Twist, "/krot/cmd_vel_world", 10)
        self.odom_pub = self.io.create_publisher(Odometry, "/mavros/local_position/odom",
                                                 qos_profile_sensor_data)
        self.out: list[PositionTarget] = []
        self.io.create_subscription(PositionTarget, "/mavros/setpoint_raw/local",
                                    self.out.append, 50)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(mux)
        self.ex.add_node(self.io)
        self.sim_ns = 0

    def spin(self, wall_s: float) -> None:
        end = time.monotonic() + wall_s
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.005)

    def set_time(self, sim_ns: int) -> None:
        self.sim_ns = sim_ns
        m = Clock()
        m.clock.sec, m.clock.nanosec = sim_ns // S, sim_ns % S
        self.clock_pub.publish(m)

    def odom(self) -> None:
        m = Odometry()
        m.pose.pose.position.z = 1.0
        m.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(m)

    def cmd(self, vx: float) -> None:
        m = Twist()
        m.linear.x = vx
        self.cmd_pub.publish(m)

    def advance(self, sim_s: float, *, step_s: float = 0.01, with_cmd: float | None = None) -> None:
        """Сдвинуть sim-время шагами; odom свежая всегда, команда — если задана."""
        for _ in range(round(sim_s / step_s)):
            self.set_time(self.sim_ns + int(step_s * S))
            self.odom()
            if with_cmd is not None:
                self.cmd(with_cmd)
            self.spin(0.01)

    def close(self) -> None:
        self.ex.remove_node(self.io)
        self.ex.remove_node(self.mux)
        self.io.destroy_node()


@pytest.fixture
def rig(make_node):
    mux = make_node(VelSetpointMux, use_sim_time=True, latch_alt_from_odom=False, hold_alt=1.0)
    r = Rig(mux)
    # дождаться discovery и первого /clock у узла
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        r.set_time(1000 * S)
        r.spin(0.05)
        if mux.get_clock().now().nanoseconds == 1000 * S and \
                r.cmd_pub.get_subscription_count() and r.odom_pub.get_subscription_count() \
                and mux._pub.get_subscription_count():
            break
    else:
        pytest.fail("узел не увидел /clock или издателей за 10с")
    yield r
    r.close()


def test_mux_runs_on_sim_clock(rig: Rig) -> None:
    assert rig.mux.get_parameter("use_sim_time").value is True
    rig.advance(0.3, with_cmd=0.2)
    assert rig.out, "mux не публикует при идущем /clock"
    last = rig.out[-1]
    stamp = last.header.stamp.sec * S + last.header.stamp.nanosec
    assert abs(stamp - rig.sim_ns) <= int(0.06 * S)             # stamp = sim-time, не wall
    assert last.velocity.x == pytest.approx(0.2)


def test_cmd_timeout_counts_sim_time_not_wall_time(rig: Rig) -> None:
    """Симуляция «медленнее реального времени»: прошло 0.6с настенных, но лишь 0.1с sim —
    команда НЕ устарела (по настенным часам была бы сброшена: 0.6 > 0.2)."""
    rig.advance(0.3, with_cmd=0.2)
    rig.out.clear()
    rig.spin(0.6)                                               # sim стоит, wall идёт
    assert rig.out == []                                        # таймер по sim-time не тикает
    rig.advance(0.1)                                            # +0.1с sim без команд
    assert rig.out and rig.out[-1].velocity.x == pytest.approx(0.2)
    assert not rig.mux._failsafe_active


def test_cmd_timeout_fires_after_0_2s_of_sim_time(rig: Rig) -> None:
    """Симуляция «быстрее реального времени»: 0.5с sim пролетают за доли секунды wall —
    failsafe срабатывает по sim-времени (0.2с), а не ждёт 0.2с настенных."""
    rig.advance(0.3, with_cmd=0.2)
    t_last_cmd = rig.sim_ns
    rig.out.clear()
    rig.advance(0.5)                                            # команд больше нет
    moving = [m for m in rig.out if m.velocity.x > 0.1]
    stopped = [m for m in rig.out if m.velocity.x == 0.0]
    assert moving and stopped
    first_zero = stopped[0].header.stamp.sec * S + stopped[0].header.stamp.nanosec
    last_moving = moving[-1].header.stamp.sec * S + moving[-1].header.stamp.nanosec
    assert last_moving < first_zero
    # граница: 0.2с sim после последней команды (+ период таймера 0.05 и шаг часов 0.01,
    # + команда могла дойти на шаг позже отправки)
    assert int(0.19 * S) <= first_zero - t_last_cmd <= int(0.29 * S)
    assert rig.mux._failsafe_active
