"""
NavigationFeed — UDP-приёмник позиции от navigation-plus.
Слушает UDP на 0.0.0.0:8000, обновляет context.robot.position_x/y/rotation.
"""
import socket
import json
import threading


class NavigationFeed:
    def __init__(self, context, host="0.0.0.0", port=8000):
        self.context = context
        self.host = host
        self.port = port
        self._running = False
        self._thread = None
        self._raw_x = -1.0  # Истинные координаты (до CybP_04 подделки)
        self._raw_y = -1.0
        self._raw_rotation = 0.0

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._listen, daemon=True)
        self._thread.start()
        self.context.lg.info(f"[NavigationFeed] Listening on {self.host}:{self.port}")

    def stop(self):
        self._running = False

    def run(self):
        """Совместимость с HandlerDispatcher (запуск в потоке)."""
        self.start()

    def _listen(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.settimeout(0.5)

        while self._running:
            try:
                data, _ = sock.recvfrom(4096)
                msg = json.loads(data.decode("utf-8"))
                self._raw_x = float(msg.get("position_x", -1.0))
                self._raw_y = float(msg.get("position_y", -1.0))
                self._raw_rotation = float(msg.get("rotation", 0.0))

                self.context.robot.position_x = self._raw_x
                self.context.robot.position_y = self._raw_y
                self.context.robot.rotation = self._raw_rotation
                self.context.robot.position_quality = float(msg.get("position_quality", 0.0))
                self.context.robot.current_zone = int(msg.get("current_zone", 0))
            except socket.timeout:
                continue
            except Exception as e:
                self.context.lg.error(f"[NavigationFeed] Error: {e}")

        sock.close()

    def get_raw_position(self):
        """Истинные координаты (до CybP_04 подделки) — для get_corner_distances."""
        return self._raw_x, self._raw_y, self._raw_rotation
