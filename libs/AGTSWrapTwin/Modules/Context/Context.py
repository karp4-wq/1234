import ast
import configparser
import json
import os
import re

from openlog import Logger

from .Robot import Robot
from .System import System


# Уровни openlog → уровни RobotSys._LogDTO.level.
# openlog имеет init/log/warn/error (плюс debug/critical по совместимости),
# RobotSys ожидает trace/debug/info/warn/error/critical.
_LG_LEVEL_MAP = {
    "init": "info",
    "log": "info",
    "info": "info",
    "debug": "debug",
    "trace": "trace",
    "warn": "warn",
    "warning": "warn",
    "error": "error",
    "critical": "critical",
}


class _LoggerProxy:
    """
    Прокси над `openlog.Logger`, который параллельно шлёт сообщения в симулятор
    через `context.rs.log(...)`. Позволяет использовать привычный API
    (`lg.log(...)`, `lg.warn(...)`, `lg.error(...)`, `lg.init(...)`), но при
    этом все сообщения попадают и в журнал файла, и в журнал АСО.

    Если RobotSys ещё не поднят (context.rs is None), дублирование просто
    пропускается — это актуально для ранних сообщений типа `init(...)`,
    которые печатаются до запуска сервера /tick.
    """

    def __init__(self, base, context):
        self._base = base
        self._context = context

    def _forward(self, method_name, args, kwargs):
        # Первый позиционный аргумент у openlog — сообщение.
        rs = getattr(self._context, "rs", None)
        if rs is None:
            return
        if not args:
            return
        message = args[0]
        level = _LG_LEVEL_MAP.get(method_name, "info")
        # init() считаем сервисным — всё равно шлём как info, но без падения,
        # если сервер ещё не готов (всё равно попадёт в очередь и уйдёт в
        # первом же /tick).
        try:
            rs.log(level, str(message))
        except Exception:
            # Никогда не ломаем локальное логирование из-за проблем транспорта.
            pass

    def _make_method(self, name):
        base_method = getattr(self._base, name)

        def wrapped(*args, **kwargs):
            result = base_method(*args, **kwargs)
            self._forward(name, args, kwargs)
            return result

        return wrapped

    # openlog-методы, которые точно используются в коде.
    def init(self, *args, **kwargs):
        return self._make_method("init")(*args, **kwargs)

    def log(self, *args, **kwargs):
        return self._make_method("log")(*args, **kwargs)

    def warn(self, *args, **kwargs):
        return self._make_method("warn")(*args, **kwargs)

    def error(self, *args, **kwargs):
        return self._make_method("error")(*args, **kwargs)

    # На случай, если кто-то решит дёрнуть ещё один уровень openlog-а —
    # прозрачно пробрасываем атрибут, оборачивая его в форвард.
    def __getattr__(self, name):
        # Вызывается, только если атрибут не найден обычным способом,
        # т.е. для всего, что не переопределено выше.
        attr = getattr(self._base, name)
        if callable(attr):
            def wrapped(*args, **kwargs):
                result = attr(*args, **kwargs)
                self._forward(name, args, kwargs)
                return result

            return wrapped
        return attr


class Context:
    def __init__(self, init_ok: bool, runtime_mode: str = "sim"):
        self.init_ok = init_ok
        self.runtime_mode = runtime_mode
        self.nav = None   # NavigationFeed instance (только в hybrid)
        self.drv = None   # DataBrokerDriver instance (только в hybrid)

        self.config = Config(self)
        _base_logger = Logger(prefix="AwC", plain=True, write_to_file=True, in_dir=True, session=True)
        # Прокси-обёртка: всё, что идёт в файловый логгер, также уходит в
        # симулятор (через self.rs.log). На момент создания self.rs ещё None —
        # ранние init-сообщения уйдут только в файл, это ожидаемо.
        self.lg = _LoggerProxy(_base_logger, self)
        self.system = System(self)
        self.robot = Robot(self)

        # Единый коннектор к симулятору ACO+ЦД (устанавливается HandlerDispatcher).
        # Остальной код должен писать в симулятор только через self.context.rs.
        self.rs = None  # type: ignore[assignment]

        self.motors_enable = False
        self.gripper_enable = False

        # Выставляется в True, пока симулятор сообщает runStatus in ("running", "paused").
        # Переход в False означает конец заезда.
        self.mission_state = False
        self.mission_checks_ok = False

        # cyb_2..cyb_5 — флаги киберпрепятствий.
        self.cybs = {}

        self.emergency_stop = False
        self.wait_flag = False

        # КП2: «контур обновлений». Инициализируется MissionHandler-ом после
        # того, как становятся известны флаги cyb_*. До этого момента — None.
        # update_env: Updates.UpdateEnvironment | None
        # last_update_report: Updates.UpdateReport | None
        self.update_env = None
        self.last_update_report = None


class Config:
    def __init__(self, context: Context):
        self.context = context
        config = configparser.ConfigParser()
        if os.path.getsize(os.path.dirname(os.path.abspath(__file__)) + "/../../config.ini") < 20:
            context.lg.error("config.ini повреждён или недоступен.")
            self.context.init_ok = False
            return
        config.read(os.path.dirname(os.path.abspath(__file__)) + "/../../config.ini")
        self.config = config

    @staticmethod
    def _detect_string_type(value: str):
        """Определяет тип строки по первому символу"""
        value = value.strip()
        if not value:
            return "string"

        first_char = value[0]
        if first_char == "[":
            return "list"
        elif first_char == "{":
            return "dict"
        elif first_char == "(":
            return "tuple"
        else:
            return "string"

    @staticmethod
    def _fix_basic_syntax_errors(value: str, expected_type: str) -> str:
        """Исправляет базовые синтаксические ошибки в строке"""
        value = value.strip()

        if expected_type == "list":
            # Исправляем отсутствующие кавычки для строк
            value = re.sub(
                r'\[([^"\[\]{}]+)\]',
                lambda m: "[" + ", ".join(f'"{item.strip()}"' for item in m.group(1).split(",")) + "]",
                value,
            )
            # Исправляем одинарные кавычки на двойные
            value = value.replace("'", '"')

        elif expected_type == "dict":
            # Исправляем одинарные кавычки на двойные
            value = value.replace("'", '"')
            # Исправляем ключи без кавычек
            value = re.sub(r"(\w+):", r'"\1":', value)

        elif expected_type == "tuple":
            # Преобразуем в список для JSON парсинга, потом обратно в tuple
            if value.startswith("(") and value.endswith(")"):
                value = "[" + value[1:-1] + "]"

        return value

    def _parse_complex_value(self, value: str):
        """Преобразует строку в соответствующий объект (список, словарь, кортеж)"""
        original_value = value
        value_type = self._detect_string_type(value)

        if value_type == "string":
            return value

        try:
            # Сначала пробуем ast.literal_eval (безопаснее)
            if value_type == "tuple":
                # Для кортежей используем ast.literal_eval напрямую
                return ast.literal_eval(original_value)
            else:
                return ast.literal_eval(value)

        except (ValueError, SyntaxError):
            try:
                # Пробуем исправить базовые ошибки
                fixed_value = self._fix_basic_syntax_errors(value, value_type)

                if value_type == "tuple":
                    # Для кортежей парсим как список, потом конвертируем
                    parsed = json.loads(fixed_value)
                    return tuple(parsed) if isinstance(parsed, list) else parsed
                else:
                    return json.loads(fixed_value)

            except (json.JSONDecodeError, ValueError, SyntaxError) as e:
                # Если не удалось исправить, логируем ошибку и возвращаем строку
                self.context.lg.error(f"Не удалось преобразовать значение '{original_value}' в {value_type}: {str(e)}")
                return original_value

    def get(self, section: str, key: str):
        try:
            if self.config[section][key] is not None:
                raw_value = self.config[section][key]

                # Сначала пробуем преобразовать в число
                try:
                    val = int(raw_value)
                    if val == 0 or val == 1:
                        return bool(val)
                    else:
                        return val
                except ValueError:
                    try:
                        val = float(raw_value)
                        return val
                    except ValueError:
                        if raw_value[0] == "|":
                            return raw_value[1:].strip()
                        else:
                            return self._parse_complex_value(raw_value)
            else:
                self.context.lg.error(f"{key} не найден в секции {section} конфига")
                return None
        except (KeyError, TypeError, IndexError):
            self.context.lg.error(f"{key} не найден в секции {section} конфига")
            return None

    def set(self, section: str, key: str, value):
        self.config.set(section, key, value)
        config_file = open(os.path.dirname(os.path.abspath(__file__)) + "/../../config.ini", "w")
        self.config.write(config_file)
