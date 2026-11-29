"""signal_node (UNO Q · Linux)

  ① 신호 상태 결정 : 타이머로 4단계 신호를 정해진 시간마다 순환
  ② 신호 상태 송신 : /traffic_light 토픽 발행 (예: "A_GREEN,B_RED")
  → MCU로 전달     : Bridge로 set_signal(a, b) 호출 → ③ LED 점등 제어

  단계   A        B        시간(파라미터)
   1    GREEN    RED      green_sec
   2    YELLOW   RED      yellow_sec
   3    RED      GREEN    green_sec
   4    RED      YELLOW   yellow_sec
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .bridge_client import BridgeClient

PHASES = [('GREEN', 'RED'), ('YELLOW', 'RED'), ('RED', 'GREEN'), ('RED', 'YELLOW')]
CODE = {'RED': 0, 'YELLOW': 1, 'GREEN': 2}   # MCU에 보내는 숫자


class SignalNode(Node):
    def __init__(self):
        super().__init__('signal_node')
        self.green_sec = self.declare_parameter('green_sec', 6.0).value
        self.yellow_sec = self.declare_parameter('yellow_sec', 2.0).value
        self.use_bridge = self.declare_parameter('use_bridge', True).value
        socket_path = self.declare_parameter('bridge_socket', '/var/run/arduino-router.sock').value

        # 늦게 실행된 노드도 마지막 신호를 받도록 transient_local 사용
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, 'traffic_light', qos)
        self.bridge = BridgeClient(socket_path) if self.use_bridge else None

        self.phase = 0
        self.phase_start = time.monotonic()
        self.apply_phase()
        self.create_timer(0.05, self.on_timer)        # ① 타이머 (경과 시간 확인)
        self.create_timer(1.0, self.publish)          # 1초마다 현재 신호 재발행
        self.get_logger().info(
            f'signal_node 시작 (초록 {self.green_sec}s, 노랑 {self.yellow_sec}s, '
            f'bridge {"사용" if self.use_bridge else "끔"})')

    def duration(self):
        return self.green_sec if self.phase in (0, 2) else self.yellow_sec

    # ① 신호 상태 결정
    def on_timer(self):
        elapsed = time.monotonic() - self.phase_start
        if elapsed >= self.duration():
            self.phase_start += self.duration()
            self.phase = (self.phase + 1) % len(PHASES)
            self.apply_phase()

    def apply_phase(self):
        a, b = PHASES[self.phase]
        self.publish()
        self.get_logger().info(f'단계 {self.phase + 1}: A_{a}, B_{b}')
        if self.bridge is not None:
            try:
                self.bridge.call('set_signal', CODE[a], CODE[b])   # → MCU LED
            except Exception as e:   # MCU가 없어도 토픽 발행은 계속
                self.get_logger().warn(f'Bridge 호출 실패: {e}')

    # ② 신호 상태 송신
    def publish(self):
        a, b = PHASES[self.phase]
        self.pub.publish(String(data=f'A_{a},B_{b}'))


def main(args=None):
    rclpy.init(args=args)
    node = SignalNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
