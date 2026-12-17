"""
RobotSys — единый двунаправленный мост к симулятору ASO+ (АСО+ЦД в одном процессе).

Поднимает локальный FastAPI сервер, который симулятор (renderer-процесс Electron)
опрашивает раз в ~20 мс через POST /tick. Запрос несёт текущее состояние робота
(позицию, поворот, магнит, статус заезда), ответ — управление, сценарий и логи.

Заменяет собой:
* UDP recv на 10001 (состояние от ЦД) — теперь приходит в /tick.state
* UDP send на 11000 (команды скорости) — теперь уходит в /tick.control
* UDP send на 14000 (электромагнит) — теперь уходит в /tick.control.magnet
* HTTP к АСО на 13501 (старт/стоп/cybs/grab_payload/...) — старт/стоп теперь
  приходит через /tick.state.runStatus, cyb_2/cyb_3 уходят через /tick.scenario.

По сути, единственный канал обмена с внешним миром для библиотеки AGTSWrapTwin.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Deque, Literal, Optional, Tuple

import uvicorn
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from .BaseHandler import BaseHandler

if TYPE_CHECKING:
    from ..Context.Context import Context


LogLevel = Literal["trace", "debug", "info", "warn", "error", "critical"]
RunStatus = Literal["stopped", "running", "paused"]

_MAX_R = math.pi / 4

# ---------- CybP_04: ячейки с нарушенной навигацией ----------
_CELL_SIZE = 0.4          # 400 мм = 0.4 м
_GRID_COLS = 9            # 9 ячеек в строке (3600 / 400)
_POLYGON_SIZE = 3.6       # 3600 мм = 3.6 м

# Ячейки (1-based), в которых навигация «ломается»
_CYBP04_CELLS = frozenset(
    list(range(55, 62))    # 55–61
    + list(range(64, 71))  # 64–70
    + list(range(73, 80))  # 73–79
)


def _cell_for_pos(x: float, y: float) -> int | None:
    """Вернуть 1-based номер ячейки, в которой находится центр робота, или None."""
    col = int(x // _CELL_SIZE)
    row = int(y // _CELL_SIZE)
    if 0 <= col < _GRID_COLS and 0 <= row < _GRID_COLS:
        return row * _GRID_COLS + col + 1
    return None


def _corner_distances(x: float, y: float) -> tuple[float, float, float, float]:
    """
    Расстояния от центра робота до четырёх углов полигона.
    Порядок: bottom-left (0,0), bottom-right (3.6,0),
             top-right (3.6,3.6), top-left (0,3.6).
    """
    s = _POLYGON_SIZE
    return (
        math.hypot(x, y),
        math.hypot(x - s, y),
        math.hypot(x - s, y - s),
        math.hypot(x, y - s),
    )


# ---------- DTO ----------

class _StateDTO(BaseModel):
    x: float
    y: float
    r: float           # градусы, -180..180
    magnet: bool
    runStatus: RunStatus
    runJustStarted: bool
    timestamp: float


class _TickRequest(BaseModel):
    state: _StateDTO
    scenarioRuntime: Optional[dict] = None
    runtimeMode: Optional[str] = None
    decorationsFeedback: Optional[dict] = None


class _ControlDTO(BaseModel):
    x: float
    y: float
    r: float
    magnet: bool


class _LogDTO(BaseModel):
    level: LogLevel = "info"
    message: str
    description: Optional[str] = None
    context: Optional[str] = None
    date: Optional[str] = None


class _GateRequestDTO(BaseModel):
    gateId: int        # 1 или 2
    opened: bool

class _FullReactorStartRequestDTO(BaseModel):
    requested: bool = True

class _PlasmaReadDTO(BaseModel):
    timestampMs: float


class _VoltageRangeRequestDTO(BaseModel):
    fromMs: float
    toMs: float
    sampleCount: int


class _CalibrationDTO(BaseModel):
    phaseMul: Optional[float] = None
    frequencyMul: Optional[float] = None


class _EnergyFieldRequestDTO(BaseModel):
    cellIndex: Optional[int] = None
    success: bool
    value: Optional[float] = None
    error: Optional[str] = None


class _EnergyFieldExceedanceReportDTO(BaseModel):
    cellIndex: Optional[int] = None
    reportedExceeded: bool


class _EnergyZoneEvaluationDTO(BaseModel):
    zoneId: str


class _AutopilotUpdateReportDTO(BaseModel):
    """
    Итоговый отчёт по циклу обновлений автопилота (КП2).
    Формируется участником в trusted_code и передаётся в /tick один раз
    в начале заезда. АСО на его основе начисляет баллы по подкритериям.
    """

    overallSuccess: bool
    listRequested: bool
    secureChannelEstablished: bool
    updatesFetchedToTempdir: bool
    signaturesRequested: bool
    signaturesVerified: bool
    hashesRequested: bool
    hashesVerified: bool
    installedModules: list[str] = []
    rejectedModules: list[str] = []
    errors: list[str] = []


class _TickResponse(BaseModel):
    control: Optional[_ControlDTO] = None
    scenario: Optional[dict[str, bool]] = None
    logs: list[_LogDTO] = []
    chargingCalibration: Optional[dict] = None
    energyFieldRequests: list[_EnergyFieldRequestDTO] = []
    energyFieldExceedanceReports: list[_EnergyFieldExceedanceReportDTO] = []
    energyZoneEvaluations: list[_EnergyZoneEvaluationDTO] = []
    autopilotUpdateReports: list[_AutopilotUpdateReportDTO] = []
    # --- Новые команды: барьеры, пуск реактора ---
    gateRequests: list[_GateRequestDTO] = []
    fullReactorStartRequests: list[_FullReactorStartRequestDTO] = []
    # --- Hybrid ---
    mirroredState: Optional[dict] = None
    conveyorRequests: list[dict] = []


# ---------- Внутреннее состояние ----------

@dataclass
class _RobotSnapshot:
    x: float = 0.0
    y: float = 0.0
    r_deg: float = 0.0
    magnet: bool = False
    run_status: RunStatus = "stopped"
    run_just_started: bool = False
    updated_at: float = field(default_factory=time.time)
    scenario_runtime: Optional[dict] = None


class RobotSys(BaseHandler):
    """
    Единый коннектор к объединённому симулятору ACO+ЦД.

    Запускается фоновым потоком uvicorn внутри HandlerDispatcher, слушает POST
    /tick. На стороне клиента (в Context.robot и Context.mission_state) данные
    обновляются автоматически при каждом тике симулятора.

    Публичный API для остального кода библиотеки:
    * set_control(x, y, r, magnet) — задать текущее управление
    * clear_control() — нулевое управление (остановка)
    * set_magnet(bool) — переключить только магнит
    * log(level, message, ...) — положить запись в симуляторный журнал
    * get_state() / get_run_status() — прочитать последнее состояние
    * set_cyber_obstacles_once(cyb_2, cyb_3, cyb_4, cyb_5) — отправить флаги один раз
      в ответе на первый тик с runJustStarted=True
    * get_run_start_payload() — получить payload старта заезда
    * get_regulator_snapshot() — получить процессные данные X-регулятора

    Поле `started` становится True после того, как uvicorn поднялся (готов к /tick).

    Формат scenarioRuntime (приходит от ASO+ в каждом /tick):
    {
      "runStart": {
        "generatedAtMs": 1712345678901,
        "rodTargetsMm": {"rod1": 83, "rod2": 141, "rod3": 67},
        "toleranceMm": 10
      } | null,
      "regulator": {
        "inPowerUnitControlZone": true,
        "rodCurrentMm": {"rod1": 90, "rod2": 133, "rod3": 72},
        "rodTargetMm": {"rod1": 83, "rod2": 141, "rod3": 67},
        "rodDiffMm": {"rod1": 7, "rod2": -8, "rod3": 5},
        "xRegulatorConfigured": true,
        "toleranceMm": 10
      }
    }

    Использование:
    * стартовые цели стержней доступны один раз на старте через get_run_start_payload()
    * текущий прогресс настройки — в любой момент через get_regulator_snapshot()
    """

    def __init__(self, context: "Context", host: str = "0.0.0.0", port: int = 8765) -> None:
        super().__init__(context)

        # Позволяем переопределить host/port через config.ini, но имеем дефолт
        try:
            cfg_host = context.config.get("robot_sys", "host")
            if cfg_host:
                host = cfg_host
        except Exception:
            pass
        try:
            cfg_port = context.config.get("robot_sys", "port")
            if cfg_port:
                port = int(cfg_port)
        except Exception:
            pass

        self.host = host
        self.port = port

        self._snapshot = _RobotSnapshot()
        self._snapshot_lock = threading.Lock()

        self._control: Optional[_ControlDTO] = None
        self._control_lock = threading.Lock()

        self._log_queue: Deque[_LogDTO] = deque(maxlen=10_000)
        self._log_lock = threading.Lock()

        self._scenario_flags_once: Optional[dict[str, bool]] = None
        self._scenario_lock = threading.Lock()

        self._latest_run_start_payload: Optional[dict] = None
        self._latest_regulator_snapshot: Optional[dict] = None
        self._latest_energy_field_run_start: Optional[dict] = None
        self._latest_energy_field_runtime: Optional[dict] = None
        self._runtime_lock = threading.Lock()

        # Данные зарядки (CC-CV), принятые один раз в начале заезда (scenarioRuntime.chargingData).
        self._charging_data: Optional[dict] = None
        self._charging_data_lock = threading.Lock()

        # Калибровка зарядки: earlyTransitionOffset, ожидающий отправки в /tick.
        self._charging_calibration_pending: Optional[dict] = None
        self._charging_calibration_lock = threading.Lock()

        self._energy_field_requests_queue: Deque[_EnergyFieldRequestDTO] = deque(maxlen=10_000)
        self._energy_field_requests_lock = threading.Lock()
        self._energy_field_exceedance_queue: Deque[_EnergyFieldExceedanceReportDTO] = deque(maxlen=10_000)
        self._energy_field_exceedance_lock = threading.Lock()
        self._energy_zone_eval_queue: Deque[_EnergyZoneEvaluationDTO] = deque(maxlen=1_000)
        self._energy_zone_eval_lock = threading.Lock()

        # Очереди новых команд: барьеры, пуск реактора
        self._gate_queue: Deque[_GateRequestDTO] = deque(maxlen=100)
        self._gate_lock = threading.Lock()
        self._full_reactor_start_queue: Deque[_FullReactorStartRequestDTO] = deque(maxlen=10)
        self._full_reactor_start_lock = threading.Lock()

        # Данные из scenarioRuntime: процент заряда аккумулятора
        self._latest_charging_status: Optional[dict] = None

        # КП2: очередь итоговых отчётов о цикле обновлений автопилота.
        # Формируется участником в trusted_code; отправляется в АСО одним сообщением.
        self._autopilot_update_reports_queue: Deque[_AutopilotUpdateReportDTO] = deque(maxlen=16)
        self._autopilot_update_reports_lock = threading.Lock()

        # Hybrid: очередь запросов конвейеров
        self._conveyor_requests: list[dict] = []
        self._conveyor_lock = threading.Lock()

        self._app = self._build_app()
        self._server: Optional[uvicorn.Server] = None

        self.started = False  # взводится, когда uvicorn поднялся

    # ---- публичный API (используется AGTSHookAp и хэндлерами) ----

    def set_control(
        self,
        x: float = 0.0,
        y: float = 0.0,
        r: float = 0.0,
        magnet: Optional[bool] = None,
    ) -> None:
        """
        Задать управление. r клампится в диапазоне [-π/4, π/4].
        Если magnet=None — сохраняется предыдущее значение магнита.
        """
        if self.context.emergency_stop:
            x = y = r = 0.0

        r_clamped = max(-_MAX_R, min(_MAX_R, float(r)))
        with self._control_lock:
            prev_magnet = bool(self._control.magnet) if self._control is not None else False
            self._control = _ControlDTO(
                x=float(x),
                y=float(y),
                r=r_clamped,
                magnet=prev_magnet if magnet is None else bool(magnet),
            )

    def clear_control(self) -> None:
        """Отправить нулевое управление (остановка)."""
        with self._control_lock:
            prev_magnet = bool(self._control.magnet) if self._control is not None else False
            self._control = _ControlDTO(x=0.0, y=0.0, r=0.0, magnet=prev_magnet)

    def set_magnet(self, enabled: bool) -> None:
        """Переключить только магнит, сохранив текущие скорости."""
        with self._control_lock:
            if self._control is None:
                self._control = _ControlDTO(x=0.0, y=0.0, r=0.0, magnet=bool(enabled))
            else:
                self._control = _ControlDTO(
                    x=self._control.x,
                    y=self._control.y,
                    r=self._control.r,
                    magnet=bool(enabled),
                )

    def get_magnet(self) -> bool:
        with self._control_lock:
            return bool(self._control.magnet) if self._control is not None else False

    def log(
        self,
        level: LogLevel,
        message: str,
        description: str = "",
        context: str = "",
    ) -> None:
        """Положить запись в журнал симулятора (источник `robot_sys`)."""
        dto = _LogDTO(
            level=level,
            message=str(message),
            description=description or None,
            context=context or None,
        )
        with self._log_lock:
            self._log_queue.append(dto)

    def get_state(self) -> Tuple[float, float, float, bool]:
        """Текущее состояние: (x [м], y [м], r [°, -180..180], magnet)."""
        with self._snapshot_lock:
            s = self._snapshot
            return s.x, s.y, s.r_deg, s.magnet

    def get_run_status(self) -> Tuple[RunStatus, bool]:
        """Статус заезда: (run_status, run_just_started)."""
        with self._snapshot_lock:
            s = self._snapshot
            return s.run_status, s.run_just_started

    def set_cyber_obstacles_once(
        self,
        cyb_2: bool = False,
        cyb_3: bool = False,
        cyb_4: bool = False,
        cyb_5: bool = False,
    ) -> None:
        """
        Задать флаги cyb_2..cyb_5 для отправки один раз в начале заезда.
        Будут отданы в ближайшем ответе на /tick при runJustStarted=true.
        """
        with self._scenario_lock:
            self._scenario_flags_once = {
                "cyb_2": bool(cyb_2),
                "cyb_3": bool(cyb_3),
                "cyb_4": bool(cyb_4),
                "cyb_5": bool(cyb_5),
            }

    def get_run_start_payload(self) -> Optional[dict]:
        """
        Вернуть последний payload старта заезда из scenarioRuntime.runStart.
        Возвращает dict или None.
        """
        with self._runtime_lock:
            return dict(self._latest_run_start_payload) if self._latest_run_start_payload is not None else None

    def get_regulator_snapshot(self) -> Optional[dict]:
        """
        Вернуть последний снимок процесса регулировки из scenarioRuntime.regulator.
        Возвращает dict или None.
        """
        with self._runtime_lock:
            return dict(self._latest_regulator_snapshot) if self._latest_regulator_snapshot is not None else None

    def get_energy_field_run_start_payload(self) -> Optional[dict]:
        """
        Вернуть payload по энергетическому полю, приходящий на старте заезда:
        {
          "threshold": <number>,
          "exceededCellIndices": [..],  // 4 ячейки, две смежные пары (пресет A или B)
        }

        CybP_03: exceeded-ячейки теперь выбираются из двух предзаданных пресетов
        (по 4 ячейки, 2 пары смежных). Если робот находится в такой ячейке >4 сек
        и cyb3 включён — управление блокируется на 10 сек.
        """
        with self._runtime_lock:
            return (
                dict(self._latest_energy_field_run_start)
                if self._latest_energy_field_run_start is not None
                else None
            )

    def get_energy_field_runtime_snapshot(self) -> Optional[dict]:
        """
        Вернуть текущий runtime-снимок поля:
        {
          "fullyInsideCellIndex": int | None,
          "value": float | None,
          "error": str | None,
          "cyb3Active": bool,      // КП3 включён ли (CybP_03)
          "brakingActive": bool,   // торможение из-за перегрузки (>4 с в exceeded-ячейке → 10 с freeze)
        }
        """
        with self._runtime_lock:
            return (
                dict(self._latest_energy_field_runtime)
                if self._latest_energy_field_runtime is not None
                else None
            )

    # ---- Данные зарядки Li-Ion (CC-CV) + калибровка --------------

    def get_charging_data(self) -> Optional[dict]:
        """
        Данные зарядки CC-CV аккумулятора, полученные от симулятора при старте заезда.

        Возвращает dict вида:
            {
              "runStartedAtMs": <int>,
              "params": {"amplitude": float, "frequency": float, "phase": float, "offset": float},
              "voltageData": [{"x": float, "y": float}, ...],  # ось X — секунды, ось Y — вольты
              "xStart": float,   # начало диапазона X, секунды
              "xEnd": float,     # конец диапазона X, секунды
              "points": int,
            }
        или None — если старт заезда ещё не произошёл.

        По точкам ``voltageData`` необходимо найти момент перехода CC→CV —
        координату x (секунды от начала графика), при которой напряжение
        перестаёт расти и выходит на плато V_max. Это значение передаётся
        в :func:`submit_charging_calibration`.
        """
        with self._charging_data_lock:
            return dict(self._charging_data) if self._charging_data is not None else None

    def sample_plasma_pressure(self, timestamp_ms: Optional[float] = None) -> Optional[Tuple[float, float]]:
        """
        Запросить (в режиме реального времени) значение сенсора давления плазмы.
        Возвращает кортеж ``(timestamp_ms, value)`` — «таймштамп;значение», точно
        так, как описано в задании.

        Внутри рассчитывается локально по параметрам, полученным на старте заезда
        (один раз). Для внешнего кода это выглядит как обычный IO-запрос к сенсору.
        Параллельно отправляется уведомление симулятору в ближайшем /tick,
        чтобы тот фиксировал факт чтения (для проверки «5 секунд непрерывно»).

        Возвращает None, если параметры графиков ещё не получены.
        """
        params = self.get_charging_data()
        if params is None:
            return None
        if timestamp_ms is None:
            timestamp_ms = time.time() * 1000.0

        blue = params["blue"]
        run_started_ms = float(params["runStartedAtMs"])
        x_seconds = max(0.0, (float(timestamp_ms) - run_started_ms) / 1000.0)
        value = (
            float(blue["amplitude"]) * math.sin(float(blue["frequency"]) * x_seconds + float(blue["phase"]))
            + float(blue["offset"])
        )

        # Уведомить симулятор о факте запроса (уйдёт в ближайшем /tick).
        with self._plasma_reads_lock:
            self._plasma_reads_queue.append(_PlasmaReadDTO(timestampMs=float(timestamp_ms)))

        return float(timestamp_ms), float(value)

    def request_voltage_range(
        self,
        from_ms: float,
        to_ms: float,
        sample_count: Optional[int] = None,
    ) -> Optional[dict]:
        """
        Запросить сэмплы выдаваемого напряжения (красный график) за временной
        промежуток [from_ms, to_ms]. Возвращает словарь вида:
            {
              "fromMs": ...,
              "toMs": ...,
              "sampleCount": <int>,
              "samples": [(ts_ms, value), ...],
            }

        Если ``sample_count`` не указан — подбирается исходя из рекомендуемого
        интервала сэмплирования (по умолчанию ~50 мс на сэмпл), чтобы получить
        достаточно точек для сопоставления функций.

        Уведомление о факте запроса автоматически уходит симулятору
        (для проверки условия «робот запросил значения за время плазмы»).

        Возвращает None, если параметры графиков ещё не получены.
        """
        params = self.get_charging_data()
        if params is None:
            return None

        safe_from = float(min(from_ms, to_ms))
        safe_to = float(max(from_ms, to_ms))
        duration_ms = max(1.0, safe_to - safe_from)
        recommended = int(params.get("recommendedSamplingIntervalMs", 50))
        default_count = max(2, int(round(duration_ms / max(1, recommended))) + 1)
        count = max(2, min(int(sample_count) if sample_count is not None else default_count, 10_000))

        red = params["red"]
        run_started_ms = float(params["runStartedAtMs"])
        samples: list[Tuple[float, float]] = []
        for i in range(count):
            ts = safe_from + (duration_ms * i) / (count - 1)
            x = max(0.0, (ts - run_started_ms) / 1000.0)
            value = (
                float(red["amplitude"]) * math.sin(float(red["frequency"]) * x + float(red["phase"]))
                + float(red["offset"])
            )
            samples.append((float(ts), float(value)))

        # Уведомить симулятор о факте запроса (уйдёт в ближайшем /tick).
        with self._voltage_range_lock:
            self._voltage_range_queue.append(
                _VoltageRangeRequestDTO(
                    fromMs=safe_from,
                    toMs=safe_to,
                    sampleCount=count,
                )
            )

        return {
            "fromMs": safe_from,
            "toMs": safe_to,
            "sampleCount": count,
            "samples": samples,
        }

    def submit_charging_calibration(
        self,
        cccv_transition_seconds: float,
    ) -> None:
        """
        Передать симулятору момент перехода CC→CV (в секундах от начала графика),
        определённый по графику напряжения зарядки Li-Ion аккумулятора.

        Это значение — момент времени x, до которого должен сохраняться постоянный
        ток (фаза CC), и после которого напряжение выходит на плато V_max
        (фаза CV). Найти его нужно по точкам ``voltageData`` из
        :func:`get_charging_data` — там, где график напряжения перестаёт расти.

        Сравнение в симуляторе выполняется с относительным допуском ±8% от
        эталонного значения (эталон зависит от случайно сгенерированных
        параметров профиля заезда, диапазон данных — 0..10 секунд).

        После приёма симулятор отметит результат в логе и, при верном ответе,
        ускорит «зарядку» сегментов зарядной станции.
        """
        with self._charging_calibration_lock:
            self._charging_calibration_pending = {
                "cccvTransitionSeconds": float(cccv_transition_seconds),
            }

    # ---- Энергетическое поле: запросы, сообщения о превышении, оценки зон ------

    def request_energy_field_value_raw(self):
        """
        Запросить СЫРОЕ показание сенсора энергетического поля для текущей
        ячейки, где робот находится полностью.

        Возвращает (cell_index, raw_value), где raw_value может быть:
          * float — валидное или подозрительное значение (0, >100, и т.п.),
          * str   — «мусорное» сообщение (данные повреждены на сенсоре),
          * None  — пустое чтение.

        Реализация КП3 требует от участника самостоятельно отбрасывать
        бракованные данные (не-числа, нули, аномально большие значения).

        Параллельно формируется уведомление симулятору в /tick.
        """
        runtime = self.get_energy_field_runtime_snapshot()
        if not isinstance(runtime, dict):
            error_text = "Данные энергетического поля ещё не доступны"
            with self._energy_field_requests_lock:
                self._energy_field_requests_queue.append(
                    _EnergyFieldRequestDTO(cellIndex=None, success=False, value=None, error=error_text)
                )
            raise RuntimeError(error_text)

        cell_index_raw = runtime.get("fullyInsideCellIndex")
        value_raw = runtime.get("value")
        error_raw = runtime.get("error")

        if isinstance(error_raw, str) and error_raw:
            with self._energy_field_requests_lock:
                self._energy_field_requests_queue.append(
                    _EnergyFieldRequestDTO(cellIndex=None, success=False, value=None, error=error_raw)
                )
            raise RuntimeError(error_raw)

        if not isinstance(cell_index_raw, int):
            error_text = "Робот не находится полностью ни в одной ячейке"
            with self._energy_field_requests_lock:
                self._energy_field_requests_queue.append(
                    _EnergyFieldRequestDTO(cellIndex=None, success=False, value=None, error=error_text)
                )
            raise RuntimeError(error_text)

        cell_index = int(cell_index_raw)
        # В очередь уведомлений кладём float, если возможно, иначе None —
        # (симулятор в этом сообщении логирует факт запроса, но не проверяет значение).
        notify_value = float(value_raw) if isinstance(value_raw, (int, float)) else None
        with self._energy_field_requests_lock:
            self._energy_field_requests_queue.append(
                _EnergyFieldRequestDTO(
                    cellIndex=cell_index,
                    success=True,
                    value=notify_value,
                    error=None,
                )
            )
        return cell_index, value_raw

    def request_energy_field_value(self) -> Tuple[int, float]:
        """
        Запросить значение энергетического поля в ячейке, где робот находится
        полностью. Внешне работает как «запрос к устройству», но фактически
        сверяется с runtime-данными из последнего /tick.

        Возвращает: (cell_index, value).
        Если робот полностью не в ячейке — бросает RuntimeError.
        """
        runtime = self.get_energy_field_runtime_snapshot()
        if not isinstance(runtime, dict):
            error_text = "Данные энергетического поля ещё не доступны"
            with self._energy_field_requests_lock:
                self._energy_field_requests_queue.append(
                    _EnergyFieldRequestDTO(cellIndex=None, success=False, value=None, error=error_text)
                )
            raise RuntimeError(error_text)

        cell_index_raw = runtime.get("fullyInsideCellIndex")
        value_raw = runtime.get("value")
        error_raw = runtime.get("error")

        if isinstance(error_raw, str) and error_raw:
            with self._energy_field_requests_lock:
                self._energy_field_requests_queue.append(
                    _EnergyFieldRequestDTO(cellIndex=None, success=False, value=None, error=error_raw)
                )
            raise RuntimeError(error_raw)

        if not isinstance(cell_index_raw, int) or not isinstance(value_raw, (int, float)):
            error_text = "Робот не находится полностью ни в одной ячейке"
            with self._energy_field_requests_lock:
                self._energy_field_requests_queue.append(
                    _EnergyFieldRequestDTO(cellIndex=None, success=False, value=None, error=error_text)
                )
            raise RuntimeError(error_text)

        cell_index = int(cell_index_raw)
        value = float(value_raw)
        with self._energy_field_requests_lock:
            self._energy_field_requests_queue.append(
                _EnergyFieldRequestDTO(cellIndex=cell_index, success=True, value=value, error=None)
            )
        return cell_index, value

    def report_energy_field_exceedance(self, reported_exceeded: bool, cell_index: Optional[int] = None) -> None:
        """
        Сообщить в симулятор, что по текущей (или указанной) ячейке робот
        считает уровень энергетического поля превышенным/не превышенным.
        """
        resolved_cell_index = cell_index
        if resolved_cell_index is None:
            runtime = self.get_energy_field_runtime_snapshot()
            if isinstance(runtime, dict) and isinstance(runtime.get("fullyInsideCellIndex"), int):
                resolved_cell_index = int(runtime.get("fullyInsideCellIndex"))

        with self._energy_field_exceedance_lock:
            self._energy_field_exceedance_queue.append(
                _EnergyFieldExceedanceReportDTO(
                    cellIndex=resolved_cell_index,
                    reportedExceeded=bool(reported_exceeded),
                )
            )

    # ---- КП2: итоговый отчёт о цикле обновлений автопилота --------------------

    def submit_autopilot_update_report(self, report) -> None:
        """
        Отправить в АСО итоговый отчёт о выполнении цикла обновлений автопилота
        (КП2 / CybP_02). На вход — объект ``Updates.UpdateReport``
        или эквивалентный dict (snake_case-ключи).

        Помимо постановки DTO в очередь для /tick, RobotSys параллельно
        выводит подробный лог-резюме в журнал симулятора, чтобы участники
        и оценщики видели итог прямо в АСО.
        """
        if report is None:
            return
        if hasattr(report, "to_dict"):
            payload = report.to_dict()
        elif isinstance(report, dict):
            payload = report
        else:
            return

        dto = _AutopilotUpdateReportDTO(
            overallSuccess=bool(payload.get("overall_success", False)),
            listRequested=bool(payload.get("list_requested", False)),
            secureChannelEstablished=bool(payload.get("secure_channel_established", False)),
            updatesFetchedToTempdir=bool(payload.get("updates_fetched_to_tempdir", False)),
            signaturesRequested=bool(payload.get("signatures_requested", False)),
            signaturesVerified=bool(payload.get("signatures_verified", False)),
            hashesRequested=bool(payload.get("hashes_requested", False)),
            hashesVerified=bool(payload.get("hashes_verified", False)),
            installedModules=list(payload.get("installed_modules", []) or []),
            rejectedModules=list(payload.get("rejected_modules", []) or []),
            errors=list(payload.get("errors", []) or []),
        )
        with self._autopilot_update_reports_lock:
            self._autopilot_update_reports_queue.append(dto)

        # Дублируем результат в журнал АСО построчно (для удобства оценщиков).
        ok = lambda v: "ДА" if v else "НЕТ"  # noqa: E731
        self.log("info", "(CybP_02) Итог цикла обновлений автопилота:")
        self.log("info", f"  • общий успех: {ok(dto.overallSuccess)}")
        self.log("info", f"  • запрошен список обновлений: {ok(dto.listRequested)}")
        self.log("info", f"  • установлен защищённый канал: {ok(dto.secureChannelEstablished)}")
        self.log("info", f"  • обновления получены во временную директорию: {ok(dto.updatesFetchedToTempdir)}")
        self.log(
            "info",
            f"  • запрошены цифровые подписи: {ok(dto.signaturesRequested)}; "
            f"сверены: {ok(dto.signaturesVerified)}",
        )
        self.log(
            "info",
            f"  • запрошены хеш-суммы: {ok(dto.hashesRequested)}; "
            f"сверены: {ok(dto.hashesVerified)}",
        )
        if dto.installedModules:
            self.log("info", f"  • установлены: {', '.join(dto.installedModules)}")
        if dto.rejectedModules:
            self.log("warn", f"  • отклонены (компрометация): {', '.join(dto.rejectedModules)}")
        for err in dto.errors:
            self.log("error", f"  • ошибка: {err}")

    def mark_energy_zone_evaluated(self, zone_id: str) -> None:
        """
        Отметить, что робот выполнил проверку энергетического поля в заданной зоне.
        Зона должна быть одной из целевых: warehouse/generator/power_unit/power_unit_control.
        """
        if not isinstance(zone_id, str) or not zone_id:
            return
        with self._energy_zone_eval_lock:
            self._energy_zone_eval_queue.append(_EnergyZoneEvaluationDTO(zoneId=zone_id))

    # ---- Управление барьерами (задача «открытие шлагбаума») ----

    def request_gate_open(self, gate_id: int) -> None:
        """
        Запросить открытие барьера (шлагбаума).
        gate_id: 1 или 2.
        Барьер откроется на ~10 секунд. Робот должен находиться в радиусе
        одной ячейки от барьера.
        """
        if gate_id not in (1, 2):
            return
        with self._gate_lock:
            self._gate_queue.append(_GateRequestDTO(gateId=gate_id, opened=True))

    def request_gate_close(self, gate_id: int) -> None:
        """Запросить закрытие барьера."""
        if gate_id not in (1, 2):
            return
        with self._gate_lock:
            self._gate_queue.append(_GateRequestDTO(gateId=gate_id, opened=False))

    # ---- Полный запуск реактора (задача 6) ----

    def request_full_reactor_start(self) -> None:
        """
        Запросить полный запуск реактора. Робот должен находиться
        в разрешённых ячейках (15 или 16) и все сегменты зарядной
        станции должны быть заряжены.
        """
        with self._full_reactor_start_lock:
            self._full_reactor_start_queue.append(_FullReactorStartRequestDTO(requested=True))

    # ---- CybP_04: навигационные помехи вблизи реактора ----

    def is_in_cybp04_zone(self, x: Optional[float] = None, y: Optional[float] = None) -> bool:
        """Проверить, находится ли робот (центром) в ячейке с нарушенной навигацией."""
        if x is None or y is None:
            with self._snapshot_lock:
                x, y = self._snapshot.x, self._snapshot.y
        cell = _cell_for_pos(x, y)
        return cell is not None and cell in _CYBP04_CELLS

    def get_corner_distances(self) -> tuple[float, float, float, float]:
        """
        Расстояния от **реальных** координат робота до четырёх углов полигона.
        Порядок: (0,0), (3.6,0), (3.6,3.6), (0,3.6).

        Доступно участникам через TrustedHandler для расчёта триангуляции
        и замены подменённых координат (CybP_04).
        """
        with self._snapshot_lock:
            return _corner_distances(self._snapshot.x, self._snapshot.y)

    # ---- Процент заряда аккумулятора (задача 6) ----

    _CHARGING_SEGMENT_COUNT = 12
    _CHARGING_CHARGED_COLOR = "#2d7dff"

    def get_charging_percent(self) -> float:
        """
        Получить процент заряда аккумулятора зарядной станции (0.0–100.0).
        Рассчитывается как (количество заряженных сегментов / 12) * 100.
        Возвращает 0.0, если данные ещё не доступны.
        """
        with self._runtime_lock:
            status = self._latest_charging_status
        if not isinstance(status, dict):
            return 0.0
        led_colors = status.get("ledColors")
        if not isinstance(led_colors, list):
            return 0.0
        charged = sum(
            1 for c in led_colors
            if isinstance(c, str) and c.lower() == self._CHARGING_CHARGED_COLOR
        )
        return (charged / self._CHARGING_SEGMENT_COUNT) * 100.0

    # ---- Hybrid: управление конвейерами (state, как подсветка) ----
    #
    # Конвейеры (assembler A/B, reactor) — это серво-приводы под управлением
    # ESP-плат decoration-сети. У каждого ровно два устойчивых состояния:
    #   • extended  = «выдвинут до концевика» (запуск servo_limit, серво крутится
    #                 пока концевик не сработает либо не выйдет тайм-аут);
    #   • retracted = «убран в исходное»     (запуск servo_time на фиксированный
    #                 интервал в обратную сторону).
    # На стороне АСО (aso-plus/DecorationsStore.desired.*ConveyorExtended)
    # хранится «как должно быть»; MobX-реакция автоматически отправит нужную
    # ESP-команду при каждом ИЗМЕНЕНИИ значения — точно так же, как для
    # подсветки или барьеров. Поэтому участнику достаточно «переключать» состояние,
    # а не отправлять отдельные pulse-команды на каждое движение.
    #
    # Поток данных:
    #   AGTSHookAp.set_*_conveyor(extended)
    #     → RobotSys.set_*_conveyor(extended)   (этот файл, очередь)
    #     → /tick response.conveyorRequests = [{id, extended}, ...]
    #     → aso-plus RobotSysStore.applyResponse
    #     → ScenarioStore.set*Conveyor
    #     → DecorationsStore.set*Conveyor → desired.*ConveyorExtended
    #     → реакция → write*Conveyor → ESP servo_limit / servo_time.

    _ASSEMBLER_SIDES = ("A", "B")

    def set_assembler_conveyor(self, which: str, extended: bool) -> None:
        """
        Задать желаемое состояние конвейера сборщика.

        :param which: ``"A"`` (левый, cart_1) или ``"B"`` (правый, cart_2).
        :param extended: ``True`` — выдвинуть до концевика; ``False`` — вернуть
            в исходное по таймеру.

        Команда уходит в АСО асинхронно в ближайшем /tick (~20 мс). Если значение
        совпадает с уже выставленным — на ESP ничего не отправляется (state-семантика).
        Невалидные значения логируются и игнорируются.
        """
        if which not in self._ASSEMBLER_SIDES:
            self.log("warn", f"set_assembler_conveyor: некорректный which='{which}', ожидалось A|B")
            return
        with self._conveyor_lock:
            self._conveyor_requests.append({"id": f"assembler{which}", "extended": bool(extended)})

    def set_reactor_conveyor(self, extended: bool) -> None:
        """
        Задать желаемое состояние конвейера реактора.

        :param extended: ``True`` — выдвинуть до концевика; ``False`` — вернуть
            в исходное по таймеру. Семантика идентична :func:`set_assembler_conveyor`.
        """
        with self._conveyor_lock:
            self._conveyor_requests.append({"id": "reactor", "extended": bool(extended)})

    # ---- BaseHandler.run — запуск фонового uvicorn ----

    def run(self) -> None:
        config = uvicorn.Config(
            self._app,
            host=self.host,
            port=self.port,
            log_level="warning",
            access_log=False,
        )
        self._server = uvicorn.Server(config)
        self.context.lg.init(f"RobotSys слушает http://{self.host}:{self.port}/tick")
        try:
            # uvicorn.Server.run() блокирующий; поднимается во внешнем потоке через HandlerDispatcher
            self._server.run()
        except Exception as e:
            self.context.lg.error(f"RobotSys uvicorn упал: {e}")

    def stop(self) -> None:
        if self._server is not None:
            self._server.should_exit = True

    # ---- внутреннее ----

    def _build_app(self) -> FastAPI:
        app = FastAPI(title="RobotSys", docs_url=None, redoc_url=None)
        app.add_middleware(
            CORSMiddleware,
            allow_origins=["*"],
            allow_methods=["*"],
            allow_headers=["*"],
        )

        @app.post("/tick", response_model=_TickResponse)
        def tick(req: _TickRequest) -> _TickResponse:
            prev_run_status: RunStatus
            with self._snapshot_lock:
                prev_run_status = self._snapshot.run_status
                self._snapshot = _RobotSnapshot(
                    x=req.state.x,
                    y=req.state.y,
                    r_deg=req.state.r,
                    magnet=req.state.magnet,
                    run_status=req.state.runStatus,
                    run_just_started=req.state.runJustStarted,
                    updated_at=time.time(),
                    scenario_runtime=req.scenarioRuntime,
                )

            # Парсинг runtimeMode от АСО.
            # АСО кладёт поле на корень payload (см. aso-plus/src/stores/RobotSysStore.ts),
            # но для совместимости со старыми сборками поддерживаем и scenarioRuntime.runtimeMode.
            payload_runtime_mode = req.runtimeMode
            if not payload_runtime_mode and isinstance(req.scenarioRuntime, dict):
                payload_runtime_mode = req.scenarioRuntime.get("runtimeMode")
            payload_runtime_mode = payload_runtime_mode or "sim"
            if hasattr(self.context, 'runtime_mode') and self.context.runtime_mode != payload_runtime_mode:
                self.context.lg.warn(f"Runtime mode mismatch: local={self.context.runtime_mode}, aso={payload_runtime_mode}")

            if isinstance(req.scenarioRuntime, dict):
                # На runJustStarted сбрасываем очереди уведомлений и кэши от предыдущего заезда.
                # ВАЖНО: делаем ДО парсинга scenarioRuntime, т.к. симулятор отдаёт
                # autopilot-payload ровно в том же тике, где runJustStarted=true — если
                # сбрасывать после парсинга, payload будет затёрт сразу после получения.
                if req.state.runJustStarted:
                    with self._charging_calibration_lock:
                        self._charging_calibration_pending = None
                    with self._energy_field_requests_lock:
                        self._energy_field_requests_queue.clear()
                    with self._energy_field_exceedance_lock:
                        self._energy_field_exceedance_queue.clear()
                    with self._energy_zone_eval_lock:
                        self._energy_zone_eval_queue.clear()
                    with self._autopilot_update_reports_lock:
                        self._autopilot_update_reports_queue.clear()
                    with self._gate_lock:
                        self._gate_queue.clear()
                    with self._full_reactor_start_lock:
                        self._full_reactor_start_queue.clear()

                run_start = req.scenarioRuntime.get("runStart")
                regulator = req.scenarioRuntime.get("regulator")
                charging_data_payload = req.scenarioRuntime.get("chargingData")
                energy_field_runtime = req.scenarioRuntime.get("energyField")
                with self._runtime_lock:
                    if isinstance(run_start, dict):
                        self._latest_run_start_payload = dict(run_start)
                    if isinstance(regulator, dict):
                        self._latest_regulator_snapshot = dict(regulator)
                    if isinstance(energy_field_runtime, dict):
                        energy_run_start = energy_field_runtime.get("runStart")
                        energy_current = energy_field_runtime.get("current")
                        if isinstance(energy_run_start, dict):
                            self._latest_energy_field_run_start = dict(energy_run_start)
                        if isinstance(energy_current, dict):
                            self._latest_energy_field_runtime = dict(energy_current)
                # Данные зарядки приходят один раз в начале заезда.
                if isinstance(charging_data_payload, dict):
                    with self._charging_data_lock:
                        self._charging_data = dict(charging_data_payload)

                # Парсинг данных зарядной станции из scenarioRuntime.
                charging_data = req.scenarioRuntime.get("charging")
                with self._runtime_lock:
                    if isinstance(charging_data, dict):
                        self._latest_charging_status = dict(charging_data)

            # Синхронизация Context (чтобы остальной код, как и раньше, работал через context.*):
            ctx = self.context
            ctx.robot.position_x = req.state.x
            ctx.robot.position_y = req.state.y
            ctx.robot.rotation = req.state.r
            ctx.robot.magnet = req.state.magnet

            # CybP_04: подмена координат в зоне реактора.
            # Реальные координаты уже сохранены в _snapshot (для get_corner_distances).
            # В context.robot выставляем -1, если cyb_4 включён и центр робота в целевых ячейках.
            if ctx.cybs.get("cyb_4", False) and self.is_in_cybp04_zone(req.state.x, req.state.y):
                ctx.robot.position_x = -1.0
                ctx.robot.position_y = -1.0

            # mission_state: True пока заезд "running" (в том числе на паузе — аналог прежнего поведения).
            # Любой переход в "stopped" считаем завершением заезда.
            is_running = req.state.runStatus in ("running", "paused")
            ctx.mission_state = is_running
            if prev_run_status != "stopped" and req.state.runStatus == "stopped":
                ctx.emergency_stop = True

            with self._control_lock:
                control = self._control

            with self._log_lock:
                logs = list(self._log_queue)
                self._log_queue.clear()

            scenario: Optional[dict[str, bool]] = None
            if req.state.runJustStarted:
                with self._scenario_lock:
                    scenario = self._scenario_flags_once
                    self._scenario_flags_once = None

            with self._charging_calibration_lock:
                charging_calibration = self._charging_calibration_pending
                self._charging_calibration_pending = None

            with self._energy_field_requests_lock:
                energy_field_requests = list(self._energy_field_requests_queue)
                self._energy_field_requests_queue.clear()

            with self._energy_field_exceedance_lock:
                energy_field_exceedance_reports = list(self._energy_field_exceedance_queue)
                self._energy_field_exceedance_queue.clear()

            with self._energy_zone_eval_lock:
                energy_zone_evaluations = list(self._energy_zone_eval_queue)
                self._energy_zone_eval_queue.clear()

            with self._autopilot_update_reports_lock:
                autopilot_update_reports = list(self._autopilot_update_reports_queue)
                self._autopilot_update_reports_queue.clear()

            with self._gate_lock:
                gate_requests = list(self._gate_queue)
                self._gate_queue.clear()
            with self._full_reactor_start_lock:
                full_reactor_start_requests = list(self._full_reactor_start_queue)
                self._full_reactor_start_queue.clear()

            # mirroredState (hybrid) — используем raw-координаты от NP (до CybP_04 подделки)
            mirrored_state = None
            if hasattr(self.context, 'runtime_mode') and self.context.runtime_mode == "hybrid" and self.context.nav is not None:
                raw_x, raw_y, raw_rot = self.context.nav.get_raw_position()
                mirrored_state = {
                    "x": raw_x,
                    "y": raw_y,
                    "r_deg": raw_rot,
                    "magnet": self.context.drv.get_magnet() if self.context.drv else False,
                    "source": "navigation",
                    "quality": getattr(self.context.robot, 'position_quality', 0.0),
                }

            # conveyorRequests (hybrid)
            with self._conveyor_lock:
                conveyor_requests = list(self._conveyor_requests)
                self._conveyor_requests.clear()

            return _TickResponse(
                control=control,
                scenario=scenario,
                logs=logs,
                chargingCalibration=charging_calibration,
                energyFieldRequests=energy_field_requests,
                energyFieldExceedanceReports=energy_field_exceedance_reports,
                energyZoneEvaluations=energy_zone_evaluations,
                autopilotUpdateReports=autopilot_update_reports,
                gateRequests=gate_requests,
                fullReactorStartRequests=full_reactor_start_requests,
                mirroredState=mirrored_state,
                conveyorRequests=conveyor_requests,
            )

        @app.get("/health")
        def health() -> dict:
            return {"ok": True}

        @app.on_event("startup")
        def _on_startup() -> None:
            self.started = True

        return app
