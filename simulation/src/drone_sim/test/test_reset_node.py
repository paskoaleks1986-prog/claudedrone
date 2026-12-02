"""Юнит-тесты reset_node (WORM1 B1-6 п.7): переходы фаз автомата на заглушках.

Настоящий узел, но: часы — ручные (_now), сервисы MAVROS и gz set_pose — заглушки.
Ни gz, ни автопилот не нужны.
"""
from __future__ import annotations

import pytest
from geometry_msgs.msg import Pose2D
from mavros_msgs.msg import State

from conftest import PubStub
from drone_sim.reset_node import ResetNode


class SrvStub:
    def __init__(self, ready: bool = True) -> None:
        self.ready = ready
        self.calls: list = []

    def service_is_ready(self) -> bool:
        return self.ready

    def call_async(self, req):
        self.calls.append(req)


class Harness:
    """Узел + ручное время + заглушки; step(dt) = сдвиг часов и один тик автомата."""

    def __init__(self, node: ResetNode) -> None:
        self.n = node
        self.t = 100.0
        node._now = lambda: self.t
        node.ready_pub, node.gate_pub, node.sp_pub = PubStub(), PubStub(), PubStub()
        node.phase_pub = PubStub()
        node.mode_srv, node.arm_srv = SrvStub(), SrvStub()
        node.cmd_srv, node.takeoff_srv = SrvStub(), SrvStub()
        self.set_pose_calls: list = []
        self.set_pose_ok = True
        node._gz_set_pose = self._set_pose
        node.count_publishers = lambda _topic: 0               # safety_guard не запущен

    def _set_pose(self, x, y, yaw) -> bool:
        self.set_pose_calls.append((x, y, yaw))
        return self.set_pose_ok

    def state(self, *, armed: bool | None = None, mode: str | None = None) -> None:
        s = State()
        s.armed = self.n.state.armed if armed is None else armed
        s.mode = self.n.state.mode if mode is None else mode
        self.n._state_cb(s)

    def step(self, dt: float = 0.5) -> str:
        self.t += dt
        self.n._fsm()
        return self.n.phase

    def reset(self, x=1.0, y=2.0, theta=0.5) -> None:
        self.n._reset_cb(Pose2D(x=x, y=y, theta=theta))

    def ready_msgs(self) -> list[bool]:
        return [m.data for m in self.n.ready_pub.msgs]

    def gate_msgs(self) -> list[bool]:
        return [m.data for m in self.n.gate_pub.msgs]


@pytest.fixture
def h(make_node) -> Harness:
    # settle_window_s=0 — только таймер: эти тесты проверяют автомат и верхнюю границу 8 с
    return Harness(make_node(ResetNode, world="pytest_world", hold_alt_m=1.0, settle_window_s=0.0))


@pytest.fixture
def hc(make_node) -> Harness:
    """Узел с условием «поза устоялась» (значения по умолчанию)."""
    return Harness(make_node(ResetNode, world="pytest_world", hold_alt_m=1.0))


def _odom(h: Harness, x=0.0, y=0.0, z=0.2) -> None:
    from nav_msgs.msg import Odometry
    m = Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = x, y, z
    h.n._odom_cb(m)


def _to_settle_arm(h: Harness) -> None:
    h.state(armed=False, mode="GUIDED")
    h.reset()
    h.step()
    h.step(3.0)
    assert h.step() == "settle_arm"


def test_arms_as_soon_as_pose_is_settled_not_after_8s(hc: Harness) -> None:
    """Ревью блока 1, п.5: ожидание до арма — условие, а не фиксированные 8 с."""
    _to_settle_arm(hc)
    t0 = hc.t
    for _ in range(40):                                # одометрия 10 Гц, поза неподвижна
        hc.t += 0.1
        _odom(hc)
        if int(round((hc.t - t0) * 10)) % 5 == 0:
            hc.n._fsm()
        if hc.n.arm_srv.calls:
            break
    assert hc.n.arm_srv.calls and 1.0 <= hc.t - t0 <= 2.1


def test_does_not_arm_while_pose_is_still_moving(hc: Harness) -> None:
    _to_settle_arm(hc)
    t0 = hc.t
    for k in range(60):                                # поза ползёт 5 см/с — не устоялась
        hc.t += 0.1
        _odom(hc, x=0.005 * k)
        if k % 5 == 4:
            hc.n._fsm()
    assert hc.n.arm_srv.calls == [] and hc.t - t0 < 8.0
    for k in range(30):                                # таймер 8 с всё равно сработает
        hc.t += 0.1
        _odom(hc, x=0.3 + 0.005 * k)
        if k % 5 == 4:
            hc.n._fsm()
    assert len(hc.n.arm_srv.calls) >= 1 and hc.t - t0 >= 8.0


def test_does_not_arm_without_fresh_odometry(hc: Harness) -> None:
    _to_settle_arm(hc)
    for _ in range(8):                                 # одометрии нет вовсе: условие не выполняется
        hc.step(0.5)
    assert hc.n.arm_srv.calls == []
    assert not hc.n._pose_settled()


def _drive_to_climb(h: Harness) -> None:
    """idle → … → climb (дрон в воздухе на старте, как после краша)."""
    h.state(armed=True, mode="GUIDED")
    h.reset()
    assert h.step() == "disarm"
    h.state(armed=False)
    assert h.step() == "ground_settle"
    h.step(2.0)
    assert h.step(0.6) == "set_mode"                            # 2.5с на земле прошли
    assert h.step() == "settle_arm"                             # режим уже GUIDED
    h.step(7.0)
    assert h.n.arm_srv.calls == []                              # EKF-settle 8с ещё идёт
    h.step(1.5)
    assert len(h.n.arm_srv.calls) == 1 and h.n.arm_srv.calls[0].value is True
    h.state(armed=True)
    assert h.step() == "climb"


def test_idle_does_nothing(h: Harness) -> None:
    assert h.step() == "idle"
    assert h.n.gate_pub.msgs == [] and h.n.ready_pub.msgs == []


def test_reset_closes_gate_and_force_disarms_in_flight(h: Harness) -> None:
    h.state(armed=True, mode="GUIDED")
    h.reset()
    assert h.n.phase == "disarm" and h.gate_msgs() == [False]   # mux заглушен сразу
    h.step()
    req = h.n.cmd_srv.calls[0]
    assert (req.command, req.param1, req.param2) == (400, 0.0, 21196.0)   # FORCE disarm
    assert h.set_pose_calls == []                               # пока armed — не телепортируем


def test_disarm_command_is_throttled(h: Harness) -> None:
    h.state(armed=True)
    h.reset()
    h.step(0.5)
    h.step(0.5)
    h.step(0.5)
    assert len(h.n.cmd_srv.calls) == 1                          # повтор не чаще cmd_retry_s=2
    h.step(1.0)
    assert len(h.n.cmd_srv.calls) == 2


def test_teleport_goes_to_requested_pose_after_disarm(h: Harness) -> None:
    h.state(armed=False)
    h.reset(x=3.0, y=-1.0, theta=1.57)
    assert h.step() == "ground_settle"
    assert h.set_pose_calls == [(3.0, -1.0, 1.57)]


def test_failed_teleport_fails_reset_and_reopens_gate(h: Harness) -> None:
    h.set_pose_ok = False
    h.state(armed=False)
    h.reset()
    assert h.step() == "idle"
    assert h.ready_msgs() == [False] and h.gate_msgs() == [False, True]


def test_set_mode_requests_guided_until_confirmed(h: Harness) -> None:
    h.state(armed=False, mode="STABILIZE")
    h.reset()
    h.step()
    h.step(3.0)
    assert h.n.phase == "set_mode"
    h.step()
    assert h.n.mode_srv.calls[0].custom_mode == "GUIDED"
    h.state(mode="GUIDED")
    assert h.step() == "settle_arm"


def test_mode_revert_during_settle_goes_back_to_set_mode(h: Harness) -> None:
    h.state(armed=False, mode="GUIDED")
    h.reset()
    h.step()
    h.step(3.0)
    assert h.step() == "settle_arm"
    h.state(mode="LAND")
    assert h.step() == "set_mode"


def test_full_cycle_reaches_ready_and_opens_gate(h: Harness) -> None:
    _drive_to_climb(h)
    assert len(h.n.takeoff_srv.calls) == 0
    h.step()
    assert len(h.n.takeoff_srv.calls) == 1
    assert h.n.takeoff_srv.calls[0].altitude == pytest.approx(1.0)   # NAV_TAKEOFF на hold_alt
    h.n.pz = 0.95                                               # ≥ 0.9·hold_alt
    assert h.step() == "hover_stab"
    h.n._hover_stream()
    assert h.n.sp_pub.last.pose.position.z == pytest.approx(1.0)     # держим высоту до mux
    for _ in range(40):
        if h.step() == "idle":
            break
    assert h.n.phase == "idle"
    assert h.ready_msgs() == [True]
    assert h.gate_msgs() == [False, True]


def test_takeoff_sent_once_and_no_setpoints_during_climb(h: Harness) -> None:
    _drive_to_climb(h)
    for _ in range(5):
        h.step()
        h.n._hover_stream()
    assert len(h.n.takeoff_srv.calls) == 1
    assert h.n.sp_pub.msgs == []                                # тишина: стрим давит NAV_TAKEOFF


def test_disarm_during_climb_returns_to_settle_arm(h: Harness) -> None:
    _drive_to_climb(h)
    h.step()
    h.state(armed=False)
    assert h.step() == "settle_arm"


def test_climb_timeout_fails_reset(h: Harness) -> None:
    _drive_to_climb(h)
    h.n.pz = 0.1
    for _ in range(40):
        if h.step() == "idle":
            break
    assert h.ready_msgs() == [False] and h.gate_msgs()[-1] is True


def test_phase_timeout_fails_stuck_reset(h: Harness) -> None:
    h.state(armed=True)                                         # disarm так и не проходит
    h.reset()
    for _ in range(100):
        if h.step() == "idle":
            break
    assert h.ready_msgs() == [False]
    assert h.t - 100.0 == pytest.approx(40.5, abs=0.6)          # phase_timeout_s = 40


def test_second_reset_ignored_while_first_is_running(h: Harness) -> None:
    h.state(armed=True)
    h.reset(x=1.0)
    h.reset(x=9.0)
    assert h.n.target.x == 1.0 and h.gate_msgs() == [False]


def test_hold_alt_param_reread_on_every_reset(h: Harness) -> None:
    from rclpy.parameter import Parameter
    h.n.set_parameters([Parameter("hold_alt_m", value=1.3)])
    h.state(armed=False)
    h.reset()
    assert h.n.hold_alt == pytest.approx(1.3)


def test_every_phase_transition_is_published(h: Harness) -> None:
    """B1-7: /krot/reset_phase — полная последовательность фаз успешного сброса."""
    _drive_to_climb(h)
    h.step()
    h.n.pz = 0.95
    for _ in range(40):
        if h.step() == "idle":
            break
    assert [m.data for m in h.n.phase_pub.msgs] == [
        "disarm", "ground_settle", "set_mode", "settle_arm", "climb", "hover_stab", "idle"]
