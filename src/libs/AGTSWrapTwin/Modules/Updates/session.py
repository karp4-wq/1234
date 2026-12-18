"""
SecureSession — защищённая сессия поверх UpdateTransport.

После успешного handshake (см. :func:`establish_secure_channel`) участник
работает только с этим объектом. Метод :meth:`send` шифрует команду
AES-GCM, отправляет на сервер, дешифрует ответ и возвращает уже
распарсенный JSON-словарь.

Поддерживаемые команды (см. ``DispatcherStub``):

* ``LIST`` — список доступных модулей.
* ``FETCH`` (args ``{"id": str}``) — загрузить файл модуля.
* ``SIGNATURES`` — получить цифровые подписи всех модулей.
* ``HASHES`` — получить SHA-256-хеши всех модулей.
"""

from __future__ import annotations

import json
from typing import Any

from .crypto import aesgcm_decrypt, aesgcm_encrypt
from .transport import UpdateTransport


# Соответствие команды → поле UpdateReport, которое нужно автоматически выставить
# в True по факту успешного выполнения вызова session.send(...).
_COMMAND_FLAG_FIELD: dict[str, str] = {
    "LIST": "list_requested",
    "SIGNATURES": "signatures_requested",
    "HASHES": "hashes_requested",
}


class SecureSession:
    def __init__(self, transport: UpdateTransport, key: bytes) -> None:
        self._transport = transport
        self._key = key
        self._report = None  # UpdateReport | None — для авто-установки флагов

    @property
    def established(self) -> bool:
        return True

    def attach_report(self, report) -> None:
        """
        Привязать ``UpdateReport`` к сессии — тогда библиотека сама будет
        выставлять флаги ``list_requested`` / ``signatures_requested`` /
        ``hashes_requested`` при успешных вызовах ``send(...)``.
        """
        self._report = report

    def send(self, command: str, args: dict[str, Any] | None = None) -> dict[str, Any]:
        """
        Отправить шифрованную команду Диспетчеру и получить распарсенный ответ.

        :param command: одна из ``LIST``/``FETCH``/``SIGNATURES``/``HASHES``.
        :param args: словарь аргументов (только для FETCH: ``{"id": str}``).
        :raises RuntimeError: при ошибке транспорта или сервера.
        """
        cmd_bytes = command.encode("ascii")
        if len(cmd_bytes) > 255:
            raise ValueError("command too long")
        args_bytes = json.dumps(args or {}).encode("utf-8") if args else b""
        plaintext = b"REQ" + bytes([len(cmd_bytes)]) + cmd_bytes + args_bytes

        nonce, ct = aesgcm_encrypt(self._key, plaintext)
        packet = b"ENC" + nonce + ct
        response = self._transport.send_raw(packet)

        if response.startswith(b"ERR"):
            raise RuntimeError(f"Сервер вернул ошибку: {response[3:].decode('utf-8', 'replace')}")
        if not response.startswith(b"ENC"):
            raise RuntimeError("Ожидался ENC-ответ, получено иное")
        resp_nonce = response[3:15]
        resp_ct = response[15:]
        try:
            resp_plain = aesgcm_decrypt(self._key, resp_nonce, resp_ct)
        except ValueError as e:
            raise RuntimeError(f"Не удалось расшифровать ответ: {e}") from e
        try:
            parsed = json.loads(resp_plain.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as e:
            raise RuntimeError(f"Некорректный JSON в ответе: {e}") from e

        # Авто-установка соответствующего флага в привязанном UpdateReport.
        field = _COMMAND_FLAG_FIELD.get(command)
        if field is not None and self._report is not None:
            try:
                setattr(self._report, field, True)
            except Exception:
                pass
        return parsed


__all__ = ["SecureSession"]
