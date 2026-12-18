"""
Модуль клиентской эмуляции «Диспетчера обновлений» для задачи КП2
(верификация обновлений подмодулей автопилота, CybP_02).

Со стороны пользовательского trusted-кода всё выглядит как обычный сетевой
обмен с удалённым сервером Диспетчера: участник открывает «сокет»
(``UpdateTransport``), выполняет handshake через готовую функцию
``establish_secure_channel(...)``, обменивается шифрованными командами
``LIST``/``FETCH``/``SIGNATURES``/``HASHES``, проверяет хеши и подписи и
сообщает итог через ``UpdateReport``.

В реальности всё работает локально внутри клиента, сервер эмулируется
объектом :class:`DispatcherStub` (см. dispatcher_stub.py). При cyb_2=True
эмулятор инжектит компрометацию — участник обязан её корректно отловить.

Публичный API (то, что использует участник):

* ``UpdateTransport`` — «сокет» к Диспетчеру (``send_raw``/``send_encrypted``).
* ``establish_secure_channel(transport, trusted_pubkey)`` → ``SecureSession``.
* ``SecureSession.send(command, payload)`` → ``dict`` (ответ).
* ``sha256(bytes) -> bytes`` — для подсчёта хеша файла.
* ``ecdsa_verify(pub_key_pem, signature, message) -> bool``.
* ``UpdateReport`` — dataclass итогового отчёта.

Публичный API для библиотеки (то, что использует MissionHandler/Context):

* ``build_update_environment(cyb_2_enabled, lg)`` → объект ``UpdateEnvironment``
  с готовыми ``transport`` и ``trusted_pubkey_pem``.
"""

from .crypto import (
    ecdsa_verify,
    establish_secure_channel,
    sha256,
)
from .dispatcher_stub import DispatcherStub
from .environment import UpdateEnvironment, build_update_environment
from .report import UpdateReport
from .session import SecureSession
from .tempdir import cleanup_tempdir, create_tempdir
from .transport import UpdateTransport

__all__ = [
    "DispatcherStub",
    "SecureSession",
    "UpdateEnvironment",
    "UpdateReport",
    "UpdateTransport",
    "build_update_environment",
    "cleanup_tempdir",
    "create_tempdir",
    "ecdsa_verify",
    "establish_secure_channel",
    "sha256",
]
