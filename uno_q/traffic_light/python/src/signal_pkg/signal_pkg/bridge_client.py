"""UNO Q 내부 Bridge(RPC) 최소 클라이언트.

Linux(Qualcomm MPU) ↔ MCU(STM32) 통신은 arduino-router가 중계한다.
  - 소켓: /var/run/arduino-router.sock (Docker 실행 시 이 파일을 컨테이너에 연결)
  - 형식: MessagePack-RPC
      요청   [0, msgid, method, params]
      응답   [1, msgid, error, result]
Arduino App Lab의 Bridge.call()과 같은 형식을 쓰며, 필요한 기능만 남겼다.
"""
import socket

import msgpack

DEFAULT_SOCKET = '/var/run/arduino-router.sock'


class BridgeClient:
    def __init__(self, path: str = DEFAULT_SOCKET, timeout: float = 2.0):
        self.path = path
        self.timeout = timeout
        self.sock = None
        self.msgid = 0
        self.unpacker = msgpack.Unpacker(raw=False)

    def connect(self):
        self.close()
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(self.timeout)
        s.connect(self.path)
        self.sock = s
        self.unpacker = msgpack.Unpacker(raw=False)

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def call(self, method: str, *params):
        """MCU 함수를 호출하고 결과를 돌려준다. 실패하면 예외 발생."""
        if self.sock is None:
            self.connect()
        self.msgid = (self.msgid + 1) % (2 ** 32)
        msgid = self.msgid
        try:
            self.sock.sendall(msgpack.packb([0, msgid, method, list(params)]))
            while True:
                for msg in self.unpacker:
                    if isinstance(msg, list) and len(msg) == 4 and msg[0] == 1 and msg[1] == msgid:
                        if msg[2] is not None:
                            raise RuntimeError(f'{method} 실패: {msg[2]}')
                        return msg[3]
                data = self.sock.recv(4096)
                if not data:
                    raise ConnectionError('router 연결 끊김')
                self.unpacker.feed(data)
        except (OSError, ConnectionError):
            self.close()   # 다음 호출 때 다시 연결
            raise
