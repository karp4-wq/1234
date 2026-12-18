"""
UpdateEnvironment — фабрика, собирающая DispatcherStub + Transport +
доверенный публичный ключ. Используется при инициализации Context.
"""

from __future__ import annotations

from dataclasses import dataclass

from .dispatcher_stub import DispatcherStub
from .transport import UpdateTransport


@dataclass
class UpdateEnvironment:
    transport: UpdateTransport
    trusted_pubkey_pem: bytes
    attack_scenario: str | None


def build_update_environment(cyb_2_enabled: bool) -> UpdateEnvironment:
    """
    Создать «контур обновлений»: эмулятор Диспетчера, транспорт к нему,
    публичный ключ Диспетчера (как если бы он был зашит в робота).
    """
    dispatcher = DispatcherStub(cyb_2_enabled=cyb_2_enabled)
    transport = UpdateTransport(dispatcher)
    return UpdateEnvironment(
        transport=transport,
        trusted_pubkey_pem=dispatcher.dispatcher_pubkey_pem,
        attack_scenario=dispatcher.attack_scenario,
    )


__all__ = ["UpdateEnvironment", "build_update_environment"]
