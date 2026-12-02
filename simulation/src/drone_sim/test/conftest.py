"""Общие фикстуры тестов drone_sim.

ИЗОЛЯЦИЯ: тесты, которые создают настоящие rclpy-узлы, уходят в отдельный
ROS_DOMAIN_ID + discovery LOCALHOST — тест НИКОГДА не видит живой стенд и не может
опубликовать setpoint настоящему дрону (узлы mux/reset создают издателей на /mavros/*).
"""
from __future__ import annotations

import os

import pytest

os.environ["ROS_DOMAIN_ID"] = os.environ.get("DRONE_SIM_TEST_DOMAIN_ID", "199")
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
os.environ.setdefault("GZ_PARTITION", "drone_sim_pytest")


@pytest.fixture(scope="session")
def ros():
    """Один rclpy-контекст на сессию pytest."""
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.shutdown()


class PubStub:
    """Заглушка издателя: копит сообщения вместо отправки в сеть."""

    def __init__(self) -> None:
        self.msgs: list = []

    def publish(self, msg) -> None:
        self.msgs.append(msg)

    @property
    def last(self):
        return self.msgs[-1]


@pytest.fixture
def make_node(ros, monkeypatch):
    """Фабрика настоящих узлов с переопределением параметров: make_node(Cls, param=value…).

    Узлы drone_sim зовут super().__init__(name) без аргументов — параметры подсовываем
    через parameter_overrides, как это делает launch.
    """
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    nodes = []

    def factory(cls, **params):
        orig = Node.__init__

        def patched(self, name, **kw):
            kw["parameter_overrides"] = [Parameter(k, value=v) for k, v in params.items()]
            orig(self, name, **kw)

        monkeypatch.setattr(Node, "__init__", patched)
        try:
            node = cls()
        finally:
            monkeypatch.setattr(Node, "__init__", orig)
        nodes.append(node)
        return node

    yield factory
    for n in nodes:
        n.destroy_node()
