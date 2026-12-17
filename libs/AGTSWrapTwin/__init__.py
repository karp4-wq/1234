import os
import time

from .Modules import HandlerDispatcher
from .Modules import Context

init_ok = True
CTX = None
HD = None


def _clear_screen() -> None:
    try:
        os.system("cls" if os.name == "nt" else "clear")
    except Exception:
        pass


def start_module(mission_code, trusted_code, runtime_mode: str = "sim"):
    """
    Стартует коннектор к симулятору ACO+ЦД и пользовательские хендлеры.

    1. Поднимает RobotSys (локальный FastAPI на /tick, host/port из config.ini).
    2. Запускает MissionHandler и TrustedHandler в отдельных потоках.
    3. Блокируется, пока context.init_ok=True; когда симулятор сообщает
       runStatus="stopped", MissionHandler завершается и сбрасывает init_ok.
    """
    global init_ok, CTX, HD
    init_ok = True
    _clear_screen()

    CTX = Context(init_ok, runtime_mode=runtime_mode)
    HD = HandlerDispatcher(CTX, init_ok)

    if CTX is None or HD is None:
        print("Модуль не инициализирован.")
        return

    HD.start(mission_code, trusted_code)
    try:
        while CTX.init_ok:
            time.sleep(0.1)
        CTX.lg.log("Завершение работы.")
    except KeyboardInterrupt:
        CTX.lg.log("KeyboardInterrupt, остановлено пользователем.")
        CTX.init_ok = False
    finally:
        try:
            HD.stop()
        except Exception:
            pass
