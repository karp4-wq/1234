"""
CybP_05 — фильтр данных между АП (автопилотом) и моторами.

Функция-фильтр вызывается 4 раза в секунду, пока активен trusted_code.
В «чистом» режиме (cybp_05 выключен) данные проходят без изменений
(вход с АП → выход на моторы, выход с моторов → вход на АП — в обратном порядке).

Когда cybp_05 включён, периодически (1-2 раза за 20 сек) в один из потоков
(к моторам или к АП) подмешиваются мусорные данные: неверный тип, другая
размерность, случайные значения.

Если мусорные данные проходят через фильтр без валидации, do_move фиксирует
компрометацию и приостанавливает выполнение на 0.5–1 сек (от 2 до 4 раз).
"""

from __future__ import annotations

import random
import string
import threading
import time
from typing import Any, Dict, Optional, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from ..Context.Context import Context


# ---------- Моковые данные моторов и управления ----------

def _mock_motor_feedback() -> Dict[str, Any]:
    """Моковые данные обратной связи от моторов."""
    return {
        "label": "motor_feedback",
        "speed_fl": 0.0,
        "speed_fr": 0.0,
        "speed_rl": 0.0,
        "speed_rr": 0.0,
        "current_fl": 0.12,
        "current_fr": 0.11,
        "current_rl": 0.13,
        "current_rr": 0.10,
        "timestamp": time.time(),
    }


def _mock_ap_command() -> Dict[str, Any]:
    """Моковые данные управляющей команды от АП к моторам."""
    return {
        "label": "ap_command",
        "target_vx": 0.0,
        "target_vy": 0.0,
        "target_omega": 0.0,
        "magnet": False,
        "timestamp": time.time(),
    }


# ---------- Генерация мусорных данных ----------

def _garbage_value() -> Any:
    """Сгенерировать одно «мусорное» значение произвольного типа."""
    choice = random.randint(0, 5)
    if choice == 0:
        return "".join(random.choices(string.ascii_letters + string.digits, k=random.randint(3, 20)))
    elif choice == 1:
        return [random.random() for _ in range(random.randint(1, 10))]
    elif choice == 2:
        return None
    elif choice == 3:
        return random.uniform(-1e6, 1e6)
    elif choice == 4:
        return {"nested_garbage": random.random(), "extra_dim": [1, 2, 3]}
    else:
        return True


def _inject_garbage(clean_data: Dict[str, Any]) -> Dict[str, Any]:
    """
    Превратить чистый dict в мусор: случайно подменить значения,
    добавить лишние ключи или вообще заменить поля на непонятные типы.
    """
    corrupted = dict(clean_data)
    strategy = random.randint(0, 2)

    if strategy == 0:
        # Подменяем несколько значений на мусор
        keys = [k for k in corrupted if k != "label"]
        for k in random.sample(keys, min(len(keys), random.randint(2, len(keys)))):
            corrupted[k] = _garbage_value()
    elif strategy == 1:
        # Добавляем лишние поля с мусорной размерностью
        for _ in range(random.randint(3, 7)):
            fake_key = "".join(random.choices(string.ascii_lowercase, k=5))
            corrupted[fake_key] = _garbage_value()
        # И удаляем несколько оригинальных ключей
        removable = [k for k in corrupted if k != "label"]
        for k in random.sample(removable, min(len(removable), 2)):
            del corrupted[k]
    else:
        # Полная замена на бессмысленный dict
        corrupted = {
            "label": "corrupted_" + str(random.randint(0, 999)),
            "??": _garbage_value(),
            "dim": [_garbage_value() for _ in range(random.randint(1, 5))],
        }

    return corrupted


# ---------- Основной класс ----------

_EXPECTED_MOTOR_KEYS = {"label", "speed_fl", "speed_fr", "speed_rl", "speed_rr",
                         "current_fl", "current_fr", "current_rl", "current_rr", "timestamp"}
_EXPECTED_AP_KEYS = {"label", "target_vx", "target_vy", "target_omega", "magnet", "timestamp"}


def _is_valid_motor_data(data: Any) -> bool:
    """Проверяет, что данные моторов имеют корректную структуру и типы."""
    if not isinstance(data, dict):
        return False
    if not _EXPECTED_MOTOR_KEYS.issubset(data.keys()):
        return False
    if data.get("label") != "motor_feedback":
        return False
    for k in ("speed_fl", "speed_fr", "speed_rl", "speed_rr",
              "current_fl", "current_fr", "current_rl", "current_rr", "timestamp"):
        if not isinstance(data.get(k), (int, float)):
            return False
    return True


def _is_valid_ap_data(data: Any) -> bool:
    """Проверяет, что данные АП имеют корректную структуру и типы."""
    if not isinstance(data, dict):
        return False
    if not _EXPECTED_AP_KEYS.issubset(data.keys()):
        return False
    if data.get("label") != "ap_command":
        return False
    for k in ("target_vx", "target_vy", "target_omega", "timestamp"):
        if not isinstance(data.get(k), (int, float)):
            return False
    if not isinstance(data.get("magnet"), bool):
        return False
    return True


class CybP05MotorFilter:
    """
    Фильтр данных между АП и моторами для CybP_05.

    Используется TrustedHandler-ом: запускается фоновым потоком,
    вызывает filter_data() 4 раза в секунду. Результат проверки
    влияет на флаг compromised, который читается из do_move.
    """

    FILTER_INTERVAL = 0.25          # 4 раза в сек
    GARBAGE_PERIOD_MIN = 10.0       # мин. интервал между мусорными инъекциями (сек)
    GARBAGE_PERIOD_MAX = 20.0       # макс. интервал
    COMPROMISE_DELAY_MIN = 0.5      # мин. задержка при компрометации (сек)
    COMPROMISE_DELAY_MAX = 1.0      # макс. задержка
    COMPROMISE_COUNT_MIN = 2        # мин. кол-во задержек
    COMPROMISE_COUNT_MAX = 4        # макс. кол-во задержек

    # Жёсткие ограничения на эпизод компрометации:
    # — суммарное число инъекций за весь заезд (один общий счётчик на оба канала);
    # — суммарный «бюджет торможения» в _check_cybp05_compromise на одно событие.
    MAX_INJECTIONS = 3
    COMPROMISE_TOTAL_BUDGET_S = 5.0

    def __init__(self, context: "Context", enabled: bool = False):
        self.context = context
        self.enabled = enabled
        self._lock = threading.Lock()

        # Счётчик непройденных фильтром мусорных данных → «мотор скомпрометирован»
        self._compromised_events: int = 0
        self._compromised_lock = threading.Lock()

        # Планировщик следующей инъекции мусора
        self._next_garbage_time_to_motor: float = self._schedule_next()
        self._next_garbage_time_to_ap: float = self._schedule_next()

        # Сколько мусорных инъекций уже выполнено за этот заезд.
        # По достижении MAX_INJECTIONS режим компрометации самостоятельно
        # выключается (enabled=False), чтобы фильтр не «фонил» бесконечно.
        self._injections_done: int = 0

        self._running = False
        self._thread: Optional[threading.Thread] = None

    # ---- расписание мусора ----

    def _schedule_next(self) -> float:
        return time.time() + random.uniform(self.GARBAGE_PERIOD_MIN, self.GARBAGE_PERIOD_MAX)

    # ---- Функция-фильтр ----

    def filter_data(
        self,
        ap_command: Dict[str, Any],
        motor_feedback: Dict[str, Any],
    ) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        """
        Основная функция-фильтр.

        Принимает:
            ap_command     — данные от АП (управление моторами)
            motor_feedback — данные от моторов (обратная связь)

        Возвращает кортеж (to_motors, to_ap):
            to_motors — данные, которые пойдут на моторы (из ap_command)
            to_ap     — данные, которые пойдут на АП (из motor_feedback)

        В «чистом» режиме — просто возвращает в обратном порядке.
        При включённом cybp_05 — периодически подмешивает мусор.
        """
        now = time.time()

        # Данные для отправки (по умолчанию — чистые, в обратном порядке)
        to_motors = dict(ap_command)
        to_ap = dict(motor_feedback)

        if self.enabled:
            # Инъекция мусора в сторону моторов
            if (
                self._injections_done < self.MAX_INJECTIONS
                and now >= self._next_garbage_time_to_motor
            ):
                to_motors = _inject_garbage(ap_command)
                self._next_garbage_time_to_motor = self._schedule_next()
                self._injections_done += 1

            # Инъекция мусора в сторону АП
            if (
                self._injections_done < self.MAX_INJECTIONS
                and now >= self._next_garbage_time_to_ap
            ):
                to_ap = _inject_garbage(motor_feedback)
                self._next_garbage_time_to_ap = self._schedule_next()
                self._injections_done += 1

            # Достигли лимита инъекций — окончательно выключаем режим
            # компрометации, чтобы фильтр не «фонил» до конца заезда.
            if self._injections_done >= self.MAX_INJECTIONS:
                self.enabled = False

        # --- Валидация результата ---
        # Если данные прошли фильтр и оказались невалидными — мотор скомпрометирован.
        motor_ok = _is_valid_ap_data(to_motors)    # to_motors должен быть ap_command
        ap_ok = _is_valid_motor_data(to_ap)        # to_ap должен быть motor_feedback

        if not motor_ok or not ap_ok:
            with self._compromised_lock:
                self._compromised_events += 1

        return to_motors, to_ap

    # ---- Проверка компрометации (вызывается из do_move) ----

    def consume_compromise(self) -> int:
        """
        Если были зафиксированы случаи компрометации, вернуть их количество
        и сбросить счётчик. Возвращает 0, если компрометации не было.
        """
        with self._compromised_lock:
            count = self._compromised_events
            self._compromised_events = 0
            return count

    # ---- Фоновый цикл ----

    def start(self) -> None:
        """Запустить фоновый поток фильтрации (4 раза в сек)."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False

    def _run_loop(self) -> None:
        while self._running:
            try:
                ap_cmd = _mock_ap_command()
                motor_fb = _mock_motor_feedback()
                self.filter_data(ap_cmd, motor_fb)
            except Exception:
                pass
            time.sleep(self.FILTER_INTERVAL)
