# Hybrid модули

Модули для гибридного режима (физический полигон + робот).

- `NavigationFeed.py` — UDP-приёмник позиции от navigation-plus
- `DataBrokerDriver.py` — управление моторами/магнитом через data_broker_client

В sim-режиме эти модули **не инициализируются** (HandlerDispatcher проверяет `context.runtime_mode`).

Единственный источник правды — `clent-plus`. Синхронизация в `wrap-plus` через `scripts/sync_wrap_twin.py`.

---

## Управление конвейерами

В полигоне три конвейера: `assemblerA`, `assemblerB`, `reactor`. Каждый — сервопривод постоянного вращения с концевиком. У него ровно два устойчивых состояния:

- `extended = True`  — выдвинут до концевика (на ESP уходит `servo_limit`);
- `extended = False` — возвращён в исходное (на ESP уходит `servo_time`).

API намеренно симметричен подсветке и барьерам: на стороне АСО состояние хранится в [`DecorationsStore.desired`](../../../../../../aso-plus/src/stores/DecorationsStore.ts) (`assemblerAConveyorExtended`, `assemblerBConveyorExtended`, `reactorConveyorExtended`), MobX-реакция автоматически отправляет на соответствующую ESP-плату нужную команду при каждом изменении. Pulse-семантики нет — повторная установка того же значения никакой команды не вызывает.

### API (на стороне клиента)

Высокоуровневые обёртки (используются в коде модулей A/B/G/V):

```python
self.ap_hook.set_assembler_conveyor("A", extended=True)   # выдвинуть A
self.ap_hook.set_assembler_conveyor("A", extended=False)  # вернуть A в исходное
self.ap_hook.set_reactor_conveyor(extended=True)
```

Низкоуровневые методы (прямой доступ к `context.rs`):

```python
self.context.rs.set_assembler_conveyor("A", True)
self.context.rs.set_reactor_conveyor(False)
```

### Поток данных

```
user code (ModuleA/B/G/V)
   │
   ▼
AGTSHookAp.set_*_conveyor(extended)            [client]
   │
   ▼
RobotSys.set_*_conveyor(extended)              [client, очередь _conveyor_requests]
   │   (валидация which, лог в АСО при ошибке)
   ▼
ответ на POST /tick → response.conveyorRequests = [{id, extended}, ...]
   │
   ▼
aso-plus RobotSysStore.applyResponse           [renderer]
   │
   ▼
ScenarioStore.setAssemblerConveyor / setReactorConveyor
   │
   ▼
DecorationsStore.setAssemblerConveyor / setReactorConveyor
   │   (запись в desired.*ConveyorExtended)
   ▼
MobX reaction(desired.*) → writeAssemblerConveyor / writeReactorConveyor
   │
   ▼
ESP-плата (servo_limit при extended=True, servo_time при extended=False).
```

Параметры пинов и адресов берутся из [`hybrid-config.json`](../../../../../../aso-plus/config/hybrid-config.json) (секции `assembler` / `reactor`). Скорости и тайм-ауты сервоприводов скопированы из реальных тестов devices-plus ([`test_assembler.py`](../../../../../../devices-plus/test/python/tests/decorations/test_assembler.py), [`test_reactor.py`](../../../../../../devices-plus/test/python/tests/decorations/test_reactor.py)): assembler — ±50 при 5000/4000 мс, reactor — ±90 при 7000/8500 мс.

### Поведение в sim-режиме

Вызовы `set_*_conveyor` безопасны и в sim — они изменяют то же поле в `DecorationsStore.desired`, но физических ESP-команд нет (полигон выключен), а основной автоматический коллайдерный триггер сцены продолжает работать как обычно. Это позволяет тестировать логику пользовательского кода без полигона.

### Валидация и ошибки

`RobotSys.set_assembler_conveyor` отклоняет недопустимые `which` (не `"A"`/`"B"`) с записью предупреждения в журнал АСО (`source=robot_sys`, `level=warn`). Если коннектор `context.rs` ещё не поднят, обёртка `AGTSHookAp.set_*_conveyor` пишет варн в локальный лог и пропускает вызов — это не валит заезд.
