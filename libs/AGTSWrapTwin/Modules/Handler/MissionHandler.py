import time
from abc import abstractmethod
from threading import Thread

from src.libs.AGTSWrapTwin.Modules import BaseHandler
from ..Updates import build_update_environment
from .libs import AGTSHookAp


class MissionHandler(BaseHandler):
    """
    Код заезда пользователя. Запускается после того, как симулятор сообщил
    `runStatus="running"` в POST /tick (флаг `runJustStarted=True` приходит
    ровно в первом таком тике — именно тогда мы успеваем передать настройки
    киберпрепятствий через control.scenario).
    """

    def __init__(self, context):
        super().__init__(context)
        self.ap_hook = AGTSHookAp(context)
        self.lg = context.lg

        self.running = True

    @abstractmethod
    def mission_code(self):
        raise NotImplementedError

    @staticmethod
    @abstractmethod
    def config_cyber_obstacles():
        """
        Должна вернуть dict с ключами cyb_2..cyb_5:
            {"cyb_2": bool, "cyb_3": bool, "cyb_4": bool, "cyb_5": bool}
        """
        raise NotImplementedError

    def _mission_code_wrapper(self):
        Thread(target=self.mission_code, daemon=True).start()

        while self.running:
            time.sleep(0.1)

    def _wait_for_start(self):
        self.lg.log("(AP) Заезд инициализирован - ожидание старта")
        while not self.context.mission_state:
            if not self.context.init_ok:
                return
            time.sleep(0.1)

    def _resolve_cyber_obstacles(self, toggles: dict):
        """
        Проверяем, что пользователь вернул dict с ключами cyb_2..cyb_5
        и передаём конфиг в RobotSys — тот отдаст её симулятору при первом
        runJustStarted-тике.
        """
        if not isinstance(toggles, dict):
            self.context.lg.error(f"config_cyber_obstacles должна вернуть dict, а не {type(toggles)}")
            return False

        required_keys = ("cyb_2", "cyb_3", "cyb_4", "cyb_5")
        for key in required_keys:
            if toggles.get(key) is None:
                self.context.lg.error(
                    f"Неверная конфигурация киберпрепятствий: требуются {required_keys}, получено {toggles}"
                )
                return False

        resolved = {k: bool(toggles[k]) for k in required_keys}
        self.context.cybs = resolved
        if self.context.rs is not None:
            self.context.rs.set_cyber_obstacles_once(**resolved)

        # КП2: подготовить «контур обновлений» для trusted_code.
        # Эмулятор Диспетчера и транспорт создаются всегда (участник может их
        # просто не использовать при cyb_2=False), но компрометация активна
        # только при cyb_2=True.
        try:
            self.context.update_env = build_update_environment(cyb_2_enabled=resolved["cyb_2"])
            if resolved["cyb_2"] and self.context.update_env.attack_scenario:
                self.context.lg.log(
                    f"(CybP_02) Диспетчер обновлений в режиме компрометации: "
                    f"{self.context.update_env.attack_scenario}"
                )
        except Exception as e:
            self.context.lg.error(f"Не удалось инициализировать контур обновлений: {e}")
            self.context.update_env = None

        return True

    def get_message_from_trusted_module(self):
        m = self.context.robot.messages.copy()
        self.context.robot.messages = []
        return m

    def do_wait(self, strategy: str = "time", duration: float = 0.5):
        if strategy == "time":
            time.sleep(duration)
        elif strategy == "flag":
            self.context.wait_flag = True
            while self.context.wait_flag:
                if not self.context.mission_state or self.context.emergency_stop:
                    break
                time.sleep(0.1)

    def run(self):
        if not self._resolve_cyber_obstacles(self.config_cyber_obstacles()):
            self.context.init_ok = False
            return
        self.context.mission_checks_ok = True

        self._wait_for_start()
        if not self.context.init_ok:
            return
        self.lg.log("Код заезда инициализирован")
        Thread(target=self._mission_code_wrapper, daemon=True).start()
        while self.context.mission_state:
            time.sleep(0.1)
        self.context.emergency_stop = True
        self.running = False
        # На всякий случай зануляем управление при выходе
        if self.context.rs is not None:
            self.context.rs.clear_control()
        self.lg.log("Заезд завершён!")
        time.sleep(0.2)
        self.context.init_ok = False
