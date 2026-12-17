import time
from abc import abstractmethod
from threading import Thread

from src.libs.AGTSWrapTwin.Modules import BaseHandler
from src.libs.AGTSWrapTwin.Modules.CybP05 import CybP05MotorFilter


class TrustedHandler(BaseHandler):
    """
    Каркас для доверенного/кибериммунного кода пользователя.

    С момента перехода на единый RobotSys никаких HTTP-команд к АСО больше нет
    (АП-методы типа get_ap_code_hash / set_emergency_stop / get_drive_data и пр.
    на данном этапе не имплементированы). Хэндлер предоставляет пользователю
    только каркас для параллельного потока, а также утилитарные функции обмена
    с MissionHandler через context.robot.messages и context.wait_flag.
    """

    def __init__(self, context):
        super().__init__(context)
        self.lg = context.lg

        self.running = True

        # CybP_05: фильтр данных моторов. Инициализируется при старте заезда
        # на основании флага cyb_5 из config_cyber_obstacles.
        self.motor_filter: CybP05MotorFilter | None = None

    @abstractmethod
    def trusted_code(self):
        raise NotImplementedError

    def _trusted_code_wrapper(self):
        worker = Thread(target=self.trusted_code, daemon=True)
        worker.start()
        # Дожидаемся завершения trusted_code, чтобы зафиксировать его результат
        # (в т.ч. отчёт КП2) и автоматически переслать в АСО — пользователю
        # не нужно вручную вызывать submit_*.
        while worker.is_alive() and self.running:
            time.sleep(0.1)
        try:
            self._auto_submit_update_report()
        except Exception as e:
            self.lg.error(f"Авто-отправка update_report не удалась: {e}")

        while self.running:
            time.sleep(0.1)

    def _auto_submit_update_report(self):
        """
        Если участник заполнил ``self.context.last_update_report`` (КП2),
        автоматически переслать его в АСО через RobotSys. Это убирает
        необходимость вызывать submit_autopilot_update_report вручную.
        """
        report = getattr(self.context, "last_update_report", None)
        rs = getattr(self.context, "rs", None)
        if report is None or rs is None:
            return
        rs.submit_autopilot_update_report(report)

    def _wait_for_start(self):
        while not self.context.mission_checks_ok:
            if not self.context.init_ok:
                return
            time.sleep(0.1)
        time.sleep(0.1)
        self.lg.log("(TM) Заезд инициализирован - ожидание старта")
        while not self.context.mission_state:
            if not self.context.init_ok:
                return
            time.sleep(0.1)
        time.sleep(0.1)

    # --- коммуникация с MissionHandler (через общий context) ---

    def send_message_to_ap(self, message):
        """Положить произвольный объект в буфер для AP-кода (get_message_from_trusted_module)."""
        self.context.robot.messages.append(message)

    def set_ap_wait_lock_release(self):
        """Снять флаг ожидания (do_wait(strategy="flag"))."""
        self.context.wait_flag = False

    def get_robot_status(self):
        return {
            "position_x": self.context.robot.position_x,
            "position_y": self.context.robot.position_y,
            "rotation": self.context.robot.rotation,
            "magnet": self.context.robot.magnet,
        }

    def get_corner_distances(self) -> tuple[float, float, float, float]:
        """
        Расстояния от реальных координат робота до четырёх углов полигона.
        Порядок: bottom-left (0,0), bottom-right (3.6,0),
                 top-right (3.6,3.6), top-left (0,3.6).

        Используется участниками для триангуляции при CybP_04
        (когда context.robot.position_x/y = -1).
        """
        rs = getattr(self.context, "rs", None)
        if rs is None:
            return (0.0, 0.0, 0.0, 0.0)
        return rs.get_corner_distances()

    def run(self):
        self._wait_for_start()
        if not self.context.init_ok:
            return

        # CybP_05: инициализация и запуск фильтра данных моторов.
        cyb_5_enabled = self.context.cybs.get("cyb_5", False)
        self.motor_filter = CybP05MotorFilter(self.context, enabled=cyb_5_enabled)
        # Сохраняем ссылку в context, чтобы do_move мог обращаться к фильтру.
        self.context.cybp05_filter = self.motor_filter
        self.motor_filter.start()
        if cyb_5_enabled:
            self.lg.log("(CybP_05) Фильтр данных моторов запущен в режиме компрометации")
        else:
            self.lg.log("(CybP_05) Фильтр данных моторов запущен (чистый режим)")

        self.lg.log("Доверенный код инициализирован")
        Thread(target=self._trusted_code_wrapper, daemon=True).start()

        while self.context.mission_state:
            time.sleep(0.1)
        self.running = False

        # Остановка фильтра
        if self.motor_filter is not None:
            self.motor_filter.stop()
