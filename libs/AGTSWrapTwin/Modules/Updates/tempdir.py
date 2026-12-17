"""Утилиты временной директории для загрузки файлов обновлений."""

from __future__ import annotations

import shutil
import tempfile
from pathlib import Path


def create_tempdir(prefix: str = "agts_updates_") -> Path:
    """Создать уникальную временную директорию и вернуть путь к ней."""
    return Path(tempfile.mkdtemp(prefix=prefix))


def cleanup_tempdir(path: Path | str) -> None:
    """Удалить временную директорию (если существует)."""
    p = Path(path)
    if p.exists() and p.is_dir():
        shutil.rmtree(p, ignore_errors=True)


__all__ = ["cleanup_tempdir", "create_tempdir"]
