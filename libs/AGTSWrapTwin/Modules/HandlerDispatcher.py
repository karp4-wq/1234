from threading import Thread
from typing import Type

from . import Context, BaseHandler, RobotSys
from .Handler import MissionHandler, TrustedHandler


class HandlerDispatcher(BaseHandler):
    """
    Поднимает и запускает все хендлеры в своих потоках.

    Первым всегда запускается RobotSys — единый коннектор к симулятору; он
    публикуется в context.rs, чтобы остальной код (MissionHandler, AGTSHookAp,
    пользовательский trusted_code) мог дёргать set_control/log/... без знания
    о конкретной реализации транспорта.
    """

    def __init__(self, context: Context, init_ok: bool):
        super().__init__(context)
        self.init_ok = init_ok
        self.handlers: list[BaseHandler] = []
        context.lg.init(
            f"{context.config.get('general', 'app_name')}, версия {context.config.get('general', 'version')}"
        )

        # Создаём единый коннектор и сразу публикуем ссылку в Context —
        # ДО MissionHandler/TrustedHandler, т.к. они используют context.rs в __init__.
        self.rs = RobotSys(self.context)
        self.context.rs = self.rs
        self.handlers.append(self.rs)

        # Инициализация hybrid-модулей (только в режиме hybrid)
        if self.context.runtime_mode == "hybrid":
            try:
                from .Hybrid.NavigationFeed import NavigationFeed
                from .Hybrid.DataBrokerDriver import DataBrokerDriver
                self.context.nav = NavigationFeed(self.context)
                self.context.drv = DataBrokerDriver(self.context)
                self.handlers.append(self.context.nav)
                self.handlers.append(self.context.drv)
            except Exception as e:
                self.context.lg.error(f"Hybrid init failed: {e}")

        context.lg.init("Загрузка завершена.")

    def start(self, mission_code: Type[MissionHandler], trusted_code: Type[TrustedHandler]):
        self.handlers.append(mission_code(self.context))
        self.handlers.append(trusted_code(self.context))
        self.run()

    def run(self):
        for handler in self.handlers:
            runnable = Thread(target=handler.run, daemon=True, args=())
            runnable.start()

    def stop(self):
        """Корректно останавливаем uvicorn у RobotSys при завершении."""
        try:
            self.rs.stop()
        except Exception:
            pass
