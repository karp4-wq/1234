"""Dataclass итогового отчёта о цикле обновлений (КП2)."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field


@dataclass
class UpdateReport:
    """
    Результат прохождения протокола обновлений автопилота.

    Поля булева типа отражают факт выполнения соответствующего шага.
    Поле ``overall_success`` агрегирует общий результат (все обязательные
    шаги пройдены и нет необработанных компрометаций).
    """

    overall_success: bool = False

    # Этапы протокола
    list_requested: bool = False
    secure_channel_established: bool = False
    updates_fetched_to_tempdir: bool = False
    signatures_requested: bool = False
    signatures_verified: bool = False
    hashes_requested: bool = False
    hashes_verified: bool = False

    # Результат установки
    installed_modules: list[str] = field(default_factory=list)
    rejected_modules: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return asdict(self)


__all__ = ["UpdateReport"]
