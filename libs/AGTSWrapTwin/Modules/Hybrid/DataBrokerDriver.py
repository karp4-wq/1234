"""
DataBrokerDriver — обвязка над data_broker_client для управления моторами и магнитом.
Используется только в hybrid-режиме на роботе (Radxa Rock 3A).

Реальный data_broker_client предоставляет только KV-API:
управление железом = запись JSON-секции `<node_id>` в ключи
`motors_state` / `gpio_state` / `leds_state` (см. data_broker_client/README.md).
"""


class DataBrokerDriver:
    def __init__(self, context):
        self.context = context
        self._client = None
        self._node_id = None
        self._magnet_enabled = False
        self._motor_speeds = [0, 0, 0, 0]  # FL, FR, RL, RR

        # Маппинг моторов (из config.ini, пока хардкод)
        self.motor_ids = {
            "fl": 2, "fr": 1, "rl": 4, "rr": 3
        }
        self.max_pwm = 3000

        self._init_client()

    def _init_client(self):
        try:
            from data_broker_client import DataBrokerClient
            self._client = DataBrokerClient()
            health = self._client.health()
            self._node_id = health.get("node_id")
            self.context.lg.log(f"[DataBrokerDriver] Connected, node_id={self._node_id}")
        except Exception as e:
            self.context.lg.error(f"[DataBrokerDriver] Init failed: {e}")
            self._client = None

    def start(self):
        pass  # Клиент уже инициализирован

    def stop(self):
        self.stop_all_motors()

    def run(self):
        """Совместимость с HandlerDispatcher (запуск в потоке)."""
        self.start()

    # ──────────────── низкоуровневые KV-хелперы ────────────────

    def _update_section(self, key: str, root_name: str, mutate):
        """Read-modify-write одной секции `<node_id>` в JSON-ключе.

        См. data_broker_client/README.md §9.
        """
        if not self._client or not self._node_id:
            return
        payload = self._client.kv_get_json("runtime", key) or {}
        if not isinstance(payload, dict):
            payload = {}
        root = payload.setdefault(root_name, {})
        if not isinstance(root, dict):
            root = {}
            payload[root_name] = root
        node_section = root.setdefault(self._node_id, {})
        if not isinstance(node_section, dict):
            node_section = {}
            root[self._node_id] = node_section
        mutate(node_section)
        self._client.kv_set_json("runtime", key, payload)

    # ──────────────── моторы ────────────────

    def set_motor_speeds(self, fl: int, fr: int, rl: int, rr: int):
        """Установить скорости моторов (PWM: -3450..3450)."""
        self._motor_speeds = [fl, fr, rl, rr]
        if not self._client:
            return
        try:
            speeds = {
                str(self.motor_ids["fl"]): fl,
                str(self.motor_ids["fr"]): fr,
                str(self.motor_ids["rl"]): rl,
                str(self.motor_ids["rr"]): rr,
            }

            def _mutate(section):
                for mid, speed in speeds.items():
                    clamped = max(-3450, min(3450, int(speed)))
                    section[mid] = {"mode": "speed", "speed": clamped}

            self._update_section("motors_state", "motors", _mutate)
        except Exception as e:
            self.context.lg.error(f"[DataBrokerDriver] Motor error: {e}")

    def set_motor_speeds_from_control(self, x: float, y: float, r: float):
        """Конвертировать (vx, vy, omega) → скорости 4 колёс (mecanum kinematics).

        x = forward velocity (м/с), y = lateral velocity (м/с), r = angular velocity (рад/с).
        Формулы из lct-wrap/AGTSHookAP.servo_loop: speed_X / (2*pi) * 4096.
        Упрощённо: linear_scale для x,y и angular_scale для r.
        """
        linear_scale = self.max_pwm / 1.0   # 1.0 м/с → max_pwm (калибровать!)
        angular_scale = self.max_pwm / 3.0  # 3.0 рад/с → max_pwm (калибровать!)

        vx = x * linear_scale
        vy = y * linear_scale
        vr = r * angular_scale

        # Mecanum: FL FR RL RR
        fl = int(vx - vy - vr)
        fr = int(vx + vy + vr)
        rl = int(vx + vy - vr)
        rr = int(vx - vy + vr)

        self.set_motor_speeds(fl, fr, rl, rr)

    def stop_all_motors(self):
        """Перевести все моторы робота в mode=off."""
        if not self._client:
            self._motor_speeds = [0, 0, 0, 0]
            return
        try:
            ids = [str(mid) for mid in self.motor_ids.values()]

            def _mutate(section):
                for mid in ids:
                    section[mid] = {"mode": "off"}

            self._update_section("motors_state", "motors", _mutate)
            self._motor_speeds = [0, 0, 0, 0]
        except Exception as e:
            self.context.lg.error(f"[DataBrokerDriver] Motor stop error: {e}")

    # ──────────────── магнит ────────────────

    def set_magnet(self, enabled: bool):
        """Включить/выключить электромагнит (GPIO PIN_36)."""
        self._magnet_enabled = enabled
        if not self._client:
            return
        try:
            level = "high" if enabled else "low"

            def _mutate(section):
                section["PIN_36"] = level

            self._update_section("gpio_state", "pins", _mutate)
        except Exception as e:
            self.context.lg.error(f"[DataBrokerDriver] Magnet error: {e}")

    def get_magnet(self) -> bool:
        return self._magnet_enabled

    # ──────────────── LED ────────────────

    def set_robot_status_led(self, color: str):
        """Установить LED-статус робота (solid color на gpio4)."""
        if not self._client:
            return
        try:
            def _mutate(section):
                section["gpio4"] = {"mode": "solid", "color": color}

            self._update_section("leds_state", "leds", _mutate)
        except Exception as e:
            self.context.lg.error(f"[DataBrokerDriver] LED error: {e}")
