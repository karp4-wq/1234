"""
UpdateTransport — «сокетоподобный» транспорт к Диспетчеру.

С точки зрения участника объект имитирует синхронный сетевой канал:
вызов :meth:`send_raw` возвращает ответ Диспетчера в виде байтов.
Дополнительный метод :meth:`send_encrypted` используется
:class:`SecureSession` после установки защищённого канала.

Реально под капотом транспорт просто маршрутизирует пакеты в
:class:`DispatcherStub`, имитируя сетевую задержку.
"""

from __future__ import annotations

import time

from .dispatcher_stub import DispatcherStub


class UpdateTransport:
    def __init__(self, dispatcher: DispatcherStub, latency_ms: float = 5.0) -> None:
        self._dispatcher = dispatcher
        self._latency_s = max(0.0, float(latency_ms) / 1000.0)

    def send_raw(self, packet: bytes) -> bytes:
        """Отправить «сетевой» пакет и получить ответ."""
        if self._latency_s:
            time.sleep(self._latency_s)
        return self._dispatcher.handle_packet(packet)


__all__ = ["UpdateTransport"]
