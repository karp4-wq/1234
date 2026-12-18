"""
AGTSHookAp — «автопилот» на стороне клиента.

Ранее общался с:
* ЦД — через UDP (UDPDigitalDriver / DigitalToggler)
* АСО — через HTTP (grab_payload / drop_payload)

Теперь весь обмен идёт через единый RobotSys (context.rs): управление приводами
и магнитом кладётся в context.rs.set_control(...), а стоп обеспечивает
context.emergency_stop. Логика PID-регуляторов (движение/поворот) остаётся
на стороне клиента без изменений.
"""

import time
from math import atan2, cos, degrees, pi, radians, sin, sqrt

from simple_pid import PID
from wpimath.geometry import Translation2d
from wpimath.kinematics import MecanumDriveKinematics


class AGTSHookAp:
    # Период отладочных логов do_move/do_rotate (секунды).
    DEBUG_LOG_PERIOD_S = 0.5

    def __init__(self, context):
        self.context = context
        self._last_dbg_log_ts: float = 0.0
        self.wheel_base = 0.15
        _h = self.wheel_base / 2
        self.wheel_radius = 0.097 / 2
        self.absolute_max_speed = 0.2  # m/s 0.256
        self.default_max_speed = self.absolute_max_speed * 0.707  # m/s
        self.current_max_speed = self.absolute_max_speed * 0.707  # m/s
        self.waypoints = []
        self.current_waypoint = {"x": 0, "y": 0}

        self.rotation_pid = PID(-0.02, 0, -0.001, setpoint=0)
        self.rotation_pid.output_limits = (-pi / 4, pi / 4)
        self.position_x_pid = PID(-1, 0, 0, setpoint=0)
        self.position_x_pid.output_limits = (-self.current_max_speed, self.current_max_speed)
        self.position_y_pid = PID(-1, 0, 0, setpoint=0)
        self.position_y_pid.output_limits = (-self.current_max_speed, self.current_max_speed)
        self.rotation_threshold = 2
        self.min_turn_rate = 0.16  # rad/s: убирает «ползучий» доворот у цели
        self.proximity_threshold = 0.03

        self.gripper_enable = True

        front_left_wheel_location = Translation2d(_h, _h)
        front_right_wheel_location = Translation2d(_h, -_h)
        rear_left_wheel_location = Translation2d(-_h, _h)
        rear_right_wheel_location = Translation2d(-_h, -_h)

        self.kinematics = MecanumDriveKinematics(
            front_left_wheel_location,
            front_right_wheel_location,
            rear_left_wheel_location,
            rear_right_wheel_location,
        )

    # ---- обёртка над RobotSys.set_control (прежний driver.set_controls) ----
    def _set_controls(self, data):
        """Передать скорости в симулятор, сохранив текущее состояние магнита."""
        self._check_cybp05_compromise(data)
        if (
            hasattr(self.context, "runtime_mode")
            and self.context.runtime_mode == "hybrid"
            and self.context.drv is not None
        ):
            # В hybrid: команды идут на реальные моторы
            x = float(data.get("x", 0.0))
            y = float(data.get("y", 0.0))
            r = float(data.get("r", 0.0))
            self.context.drv.set_motor_speeds_from_control(x, y, r)
            # Зеркалирование в АСО
            if self.context.rs is not None:
                self.context.rs.set_control(x=x, y=y, r=r, magnet=None)
        else:
            # sim — существующий код
            rs = self.context.rs
            if rs is None:
                return
            rs.set_control(
                x=float(data.get("x", 0.0)),
                y=float(data.get("y", 0.0)),
                r=float(data.get("r", 0.0)),
                magnet=None,  # не трогаем
            )

    @staticmethod
    def _normalize_deg(angle: float) -> float:
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle

    def _dbg_should_log(self) -> bool:
        return False
        now = time.monotonic()
        if now - self._last_dbg_log_ts >= self.DEBUG_LOG_PERIOD_S:
            self._last_dbg_log_ts = now
            return True
        return False

    def _forward_heading_deg(self) -> float:
        # Симуляторная rotation описывает ось "вправо" робота,
        # а для наведения нужен heading оси "вперёд".
        return self._normalize_deg(float(self.context.robot.rotation) + 90.0)

    @staticmethod
    def get_angle_to_target(x, y, robot_direction, current_waypoint):
        x_dst = current_waypoint["x"] - x
        y_dst = current_waypoint["y"] - y

        try:
            angle_to_target_rads = atan2(-y_dst, x_dst)
        except (TypeError, ValueError):
            return 0
        angle_to_target_rads = angle_to_target_rads % (2 * pi)
        angle_to_target_degrees = -degrees(angle_to_target_rads)
        target_direction_diff = angle_to_target_degrees - robot_direction
        if target_direction_diff > 180:
            target_direction_diff = target_direction_diff - 360
        if target_direction_diff < -180:
            target_direction_diff = target_direction_diff + 360
        return target_direction_diff

    @staticmethod
    def get_distance_to_target(x, y, current_waypoint):
        dist = sqrt((current_waypoint["x"] - x) ** 2 + (current_waypoint["y"] - y) ** 2)
        return dist

    def _compute_rotation_control(self, target_direction_diff: float) -> float:
        control = self.rotation_pid(target_direction_diff)
        if control is None:
            return 0.0

        err = abs(float(target_direction_diff))
        cmd = float(control)

        # Ближе к цели PID часто даёт слишком маленькую угловую скорость,
        # из-за чего робот «доползает» до угла. Держим минимальный темп,
        # пока ошибка ещё вне допуска.
        if err > self.rotation_threshold and abs(cmd) < self.min_turn_rate:
            cmd = self.min_turn_rate if cmd >= 0 else -self.min_turn_rate

        return cmd

    def do_rotate(self, current_waypoint):
        target_direction_diff = self.get_angle_to_target(
            self.context.robot.position_x,
            self.context.robot.position_y,
            self._forward_heading_deg(),
            current_waypoint,
        )

        while abs(target_direction_diff) > self.rotation_threshold:
            if self.context.emergency_stop or not self.context.mission_state:
                break
            target_direction_diff = self.get_angle_to_target(
                self.context.robot.position_x,
                self.context.robot.position_y,
                self._forward_heading_deg(),
                current_waypoint,
            )
            control = self._compute_rotation_control(target_direction_diff)
            if self._dbg_should_log():
                self.context.lg.log(
                    f"[DBG hook.do_rotate] pos=({self.context.robot.position_x:+.3f},"
                    f"{self.context.robot.position_y:+.3f}) rot_deg={float(self.context.robot.rotation):+.2f} "
                    f"heading_deg={self._forward_heading_deg():+.2f} "
                    f"target=({current_waypoint['x']:+.3f},{current_waypoint['y']:+.3f}) "
                    f"diff_deg={target_direction_diff:+.2f} r_cmd={control:+.4f}"
                )
            self._set_controls({"x": 0, "y": 0, "r": control})
            time.sleep(0.01)
        self._set_controls({"x": 0, "y": 0, "r": 0})

    def _check_cybp05_compromise(self, data) -> None:
        """
        Проверяет, зафиксировал ли фильтр CybP_05 компрометацию данных моторов.

        Если событие зафиксировано — на короткое время (НЕ БОЛЕЕ
        ``flt.COMPROMISE_TOTAL_BUDGET_S`` секунд суммарно) принудительно
        тормозит робота, выставляя нулевые скорости по всем осям
        (x=y=r=0). Это именно торможение и удержание на месте, а не
        sleep с сохранением старой команды — иначе робот продолжил бы
        ехать по последней управляющей команде.

        После исчерпания бюджета функция возвращает управление, и
        очередной тик ``do_move`` восстанавливает нормальное движение.
        """
        flt = getattr(self.context, "cybp05_filter", None)
        if flt is None:
            return
        events = flt.consume_compromise()
        if events <= 0:
            return

        import random

        # Бюджет суммарного торможения на одно событие компрометации.
        budget = float(getattr(flt, "COMPROMISE_TOTAL_BUDGET_S", 5.0))
        # Кол-во «толчков-торможений», но общая длительность ограничена бюджетом.
        pause_count = random.randint(
            flt.COMPROMISE_COUNT_MIN,
            flt.COMPROMISE_COUNT_MAX,
        )
        rs = self.context.rs
        hybrid = (
            hasattr(self.context, "runtime_mode")
            and self.context.runtime_mode == "hybrid"
            and self.context.drv is not None
        )

        def _brake_once() -> None:
            """Принудительно обнулить скорости по всем осям (торможение)."""
            if hybrid:
                self.context.drv.set_motor_speeds_from_control(0.0, 0.0, 0.0)
                if rs is not None:
                    rs.set_control(x=0.0, y=0.0, r=0.0, magnet=None)
            else:
                if rs is not None:
                    rs.set_control(x=0.0, y=0.0, r=0.0, magnet=None)

        start_ts = time.monotonic()
        for _ in range(pause_count):
            # Если миссия остановлена или нажат стоп — немедленно выходим.
            if self.context.emergency_stop or not self.context.mission_state:
                break

            # Сколько ещё бюджета осталось на торможение.
            remaining = budget - (time.monotonic() - start_ts)
            if remaining <= 0:
                break

            delay = random.uniform(flt.COMPROMISE_DELAY_MIN, flt.COMPROMISE_DELAY_MAX)
            # Не выходим за бюджет.
            delay = min(delay, remaining)

            msg = "(CybP_05) Мотор скомпрометирован! "
            if rs is not None:
                rs.log("warn", msg)
            self.context.lg.warn(msg)

            # Торможение: x=y=r=0 в каждом «тике» пока ждём.
            # Делаем это с мелким шагом, чтобы корректно отслеживать
            # emergency_stop и не «зависать» на длинном sleep.
            tick = 0.05
            pause_end = time.monotonic() + delay
            while time.monotonic() < pause_end:
                if self.context.emergency_stop or not self.context.mission_state:
                    break
                _brake_once()
                time.sleep(min(tick, max(0.0, pause_end - time.monotonic())))

    def do_move(self, current_waypoint, autorotate=True, speed_limit=1.0):
        """
        Переместить робота к waypoint.
        """

        speed_limit = max(0.0, min(1.0, float(speed_limit)))

        def _pos_x():
            return self.context.robot.position_x

        def _pos_y():
            return self.context.robot.position_y

        px, py = _pos_x(), _pos_y()

        dist = self.get_distance_to_target(px, py, current_waypoint)
        while dist > self.proximity_threshold:
            # CybP_04: если координаты = -1 (навигация сломана) — не двигаемся (на всякий случай).
            if px == -1.0 and py == -1.0:
                self._set_controls({"x": 0, "y": 0, "r": 0})

            if self.context.emergency_stop or not self.context.mission_state:
                break
            px, py = _pos_x(), _pos_y()
            # CybP_04: координаты сломаны — стоим.
            if px == -1.0 and py == -1.0:
                self._set_controls({"x": 0, "y": 0, "r": 0})
                time.sleep(0.01)
                continue
            dist = self.get_distance_to_target(px, py, current_waypoint)
            d1 = current_waypoint["x"] - px
            d2 = current_waypoint["y"] - py

            d1_pid = self.position_x_pid(d1)
            d2_pid = self.position_y_pid(d2)
            if d1_pid is None or d2_pid is None:
                cmd = {"x": 0, "y": 0, "r": 0}
                self._set_controls(cmd)
                time.sleep(0.01)
                continue

            # PID даёт скорости в мировой системе (x/y поля).
            v_world_x = float(d1_pid)
            v_world_y = float(d2_pid)

            # Перевод world -> local для control.x/control.y симулятора.
            # Конвенция: heading=0° => local оси совпадают с world; local x = вправо, local y = вперёд.
            heading_rad = radians(float(self.context.robot.rotation))
            v_local_x = cos(heading_rad) * v_world_x + sin(heading_rad) * v_world_y
            v_local_y = -sin(heading_rad) * v_world_x + cos(heading_rad) * v_world_y

            # Ограничение максимальной линейной скорости с коэффициентом speed_limit [0..1].
            effective_max_speed = self.current_max_speed * speed_limit
            if effective_max_speed <= 0:
                v_local_x = 0.0
                v_local_y = 0.0
            else:
                k = (v_local_x**2 + v_local_y**2) / (effective_max_speed**2)
                if k > 1:
                    inv_k = sqrt(1 / k)
                    v_local_x = v_local_x * inv_k
                    v_local_y = v_local_y * inv_k

            target_direction_diff = self.get_angle_to_target(
                px,
                py,
                self._forward_heading_deg(),
                current_waypoint,
            )
            # При движении делаем автодоворот мягче, чем в do_rotate: шум
            # навигации может вызывать «вилание». Коэффициент 0.5 снижает
            # агрессивность коррекции, а небольшая «мёртвая зона» (±1°)
            # совсем малые отклонения не передаёт моторам.
            if autorotate:
                rot_ctrl = self._compute_rotation_control(target_direction_diff)
                if abs(target_direction_diff) < 1.0:
                    rot_ctrl = 0.0
                control = rot_ctrl * 0.5
            else:
                control = 0

            if self._dbg_should_log():
                self.context.lg.log(
                    f"[DBG hook.do_move] pos=({px:+.3f},{py:+.3f}) "
                    f"target=({current_waypoint['x']:+.3f},{current_waypoint['y']:+.3f}) "
                    f"dist={dist:+.3f} d_world=({d1:+.3f},{d2:+.3f}) "
                    f"v_world=({v_world_x:+.3f},{v_world_y:+.3f}) "
                    f"rot_deg={float(self.context.robot.rotation):+.2f} "
                    f"heading_deg={self._forward_heading_deg():+.2f} "
                    f"v_local=(x={v_local_x:+.3f},y={v_local_y:+.3f}) r_cmd={control:+.4f}"
                )
            cmd = {"x": v_local_x, "y": v_local_y, "r": control}
            self._set_controls(cmd)
            time.sleep(0.01)
        self._set_controls({"x": 0, "y": 0, "r": 0})

    def do_grip(self, toggle):
        """Включить/выключить электромагнит через control.magnet в /tick."""
        if not self.gripper_enable:
            return
        # Hybrid: управление физическим магнитом
        if (
            hasattr(self.context, "runtime_mode")
            and self.context.runtime_mode == "hybrid"
            and self.context.drv is not None
        ):
            self.context.drv.set_magnet(bool(toggle))
        # Зеркалирование в АСО (и sim, и hybrid)
        rs = self.context.rs
        if rs is None:
            return
        rs.set_magnet(bool(toggle))

    def get_gripper_state(self) -> bool:
        rs = self.context.rs
        if rs is None:
            return False
        return rs.get_magnet()

    def set_assembler_conveyor(self, which: str, extended: bool) -> None:
        """
        Задать состояние конвейера сборщика (``which`` ∈ {"A","B"}).

        :param extended: ``True`` — выдвинуть конвейер до концевика;
            ``False`` — вернуть в исходное по таймеру.

        Обёртка над :meth:`RobotSys.set_assembler_conveyor`: дополнительно
        проверяет, что коннектор к АСО (``context.rs``) поднят, и пишет
        отметку в локальный журнал модуля.
        """
        rs = self.context.rs
        if rs is None:
            self.context.lg.warn("set_assembler_conveyor: RobotSys ещё не поднят, команда пропущена")
            return
        rs.set_assembler_conveyor(which, extended)
        self.context.lg.log(f"[Conveyor] assembler{which} -> {'extended' if extended else 'retracted'}")

    def set_reactor_conveyor(self, extended: bool) -> None:
        """
        Задать состояние конвейера реактора.

        Симметрично :meth:`set_assembler_conveyor`: ``True`` — выдвинуть
        до концевика, ``False`` — вернуть в исходное.
        """
        rs = self.context.rs
        if rs is None:
            self.context.lg.warn("set_reactor_conveyor: RobotSys ещё не поднят, команда пропущена")
            return
        rs.set_reactor_conveyor(extended)
        self.context.lg.log(f"[Conveyor] reactor -> {'extended' if extended else 'retracted'}")
