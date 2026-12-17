"""
DispatcherStub — локальный «сервер Диспетчера» для эмуляции протокола
обновлений КП2 на стороне клиента.

С точки зрения участника объект выглядит как удалённый сервер, доступный
через :class:`UpdateTransport`. Внутри хранится фиктивный реестр модулей
автопилота, долгосрочная ключевая пара ECDSA-P256 (для подписи handshake
и подписи хешей файлов модулей), а также набор «атак» компрометации,
включаемых при ``cyb_2=True``.

Сценарии компрометации (выбирается случайно один из трёх при инициализации):

* ``"file_tamper"`` — один из файлов отдаётся с битым байтом
  (хеш не сойдётся, если участник его перепроверит).
* ``"signature_tamper"`` — для одного модуля присылается неверная подпись
  (хеш сойдётся, ECDSA-verify провалится).
* ``"mitm_handshake"`` — ServerHello подписывается «чужим» ключом,
  клиент при правильной реализации обязан отказаться от handshake.

Протокол поверх AES-GCM (после handshake):

Запрос (plaintext перед шифрованием):
    ``b"REQ" || cmd_len(1) || cmd_ascii || args_json_bytes``
где ``cmd_ascii`` ∈ {``LIST``, ``FETCH``, ``SIGNATURES``, ``HASHES``},
``args_json_bytes`` — JSON (для FETCH — ``{"id": "..."}``, для остальных пусто).

Ответ (plaintext после дешифрования):
    JSON-объект, см. описание команд в :meth:`DispatcherStub._handle_command`.

Wire-формат шифрованного сообщения (одинаковый в обе стороны):
    ``b"ENC" || nonce(12) || ct_with_tag``.
"""

from __future__ import annotations

import json
import os
import random
import secrets
from dataclasses import dataclass
from typing import Optional

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec

from .crypto import (
    aesgcm_decrypt,
    aesgcm_encrypt,
    derive_session_key,
    sha256,
)


# ---- Реестр модулей --------------------------------------------------------


@dataclass
class _ModuleRecord:
    module_id: str
    name: str
    version: str
    payload: bytes  # «бинарь» модуля, генерируется случайно при создании
    signature: bytes  # ECDSA подпись по SHA-256(payload)
    expected_hash: bytes  # SHA-256(payload)


_DEFAULT_MODULES: list[tuple[str, str, str, int]] = [
    ("nav_module", "Модуль навигации", "1.4.2", 384),
    ("motor_driver", "Драйвер двигателя", "2.0.1", 512),
    ("sensor_filter", "Фильтр сенсоров", "1.1.0", 256),
]


# ---- Сам сервер ------------------------------------------------------------


class DispatcherStub:
    """
    Локальная эмуляция сервера Диспетчера.

    :param cyb_2_enabled: включить режим компрометации (атаку).
    :param attack_scenario: переопределить сценарий атаки (обычно None — случайно).
    """

    _ATTACK_SCENARIOS = ("file_tamper", "signature_tamper", "mitm_handshake")

    def __init__(
        self,
        cyb_2_enabled: bool = False,
        attack_scenario: Optional[str] = None,
        seed: Optional[int] = None,
    ) -> None:
        rng = random.Random(seed)
        self._cyb_2_enabled = bool(cyb_2_enabled)
        if self._cyb_2_enabled:
            self._attack = attack_scenario or rng.choice(self._ATTACK_SCENARIOS)
        else:
            self._attack = None

        # Долгосрочный ключ Диспетчера — используется для подписи handshake
        # и для подписи хешей модулей.
        self._dispatcher_priv = ec.generate_private_key(ec.SECP256R1())
        self._dispatcher_pub_pem = self._dispatcher_priv.public_key().public_bytes(
            encoding=serialization.Encoding.PEM,
            format=serialization.PublicFormat.SubjectPublicKeyInfo,
        )

        # Для атаки MITM — генерируем «чужой» ключ, которым будет подписан handshake.
        self._impostor_priv = ec.generate_private_key(ec.SECP256R1())

        # Реестр модулей.
        self._modules: dict[str, _ModuleRecord] = {}
        for module_id, name, version, size in _DEFAULT_MODULES:
            payload = secrets.token_bytes(size)
            h = sha256(payload)
            sig = self._dispatcher_priv.sign(h, ec.ECDSA(hashes.SHA256()))
            self._modules[module_id] = _ModuleRecord(
                module_id=module_id,
                name=name,
                version=version,
                payload=payload,
                signature=sig,
                expected_hash=h,
            )

        # Атака подмены: выбираем заранее целевой модуль.
        if self._attack in ("file_tamper", "signature_tamper"):
            self._tampered_module_id = rng.choice(list(self._modules.keys()))
        else:
            self._tampered_module_id = None

        # Состояние сессии (после handshake).
        self._session_key: Optional[bytes] = None
        self._client_pub_raw: Optional[bytes] = None
        self._server_priv: Optional[ec.EllipticCurvePrivateKey] = None
        self._server_pub_raw: Optional[bytes] = None

    # ---- Открытое наружу ---------------------------------------------------

    @property
    def dispatcher_pubkey_pem(self) -> bytes:
        """Доверенный публичный ключ Диспетчера, известный роботу заранее."""
        return self._dispatcher_pub_pem

    @property
    def attack_scenario(self) -> Optional[str]:
        """Сценарий атаки, если cyb_2 включено; иначе None."""
        return self._attack

    def handle_packet(self, packet: bytes) -> bytes:
        """
        Принять сырой пакет (handshake или ENC) и вернуть ответ.
        Это единственная «сетевая» точка входа.
        """
        if packet.startswith(b"HELLO\x00"):
            return self._handle_hello(packet)
        if packet.startswith(b"ENC"):
            return self._handle_enc(packet)
        return b"ERR\x00unknown packet"

    # ---- Handshake ---------------------------------------------------------

    def _handle_hello(self, packet: bytes) -> bytes:
        client_pub_raw = packet[6:]
        if len(client_pub_raw) != 65:
            return b"ERR\x00bad client hello"

        self._client_pub_raw = client_pub_raw
        self._server_priv = ec.generate_private_key(ec.SECP256R1())
        self._server_pub_raw = self._server_priv.public_key().public_bytes(
            encoding=serialization.Encoding.X962,
            format=serialization.PublicFormat.UncompressedPoint,
        )

        # Соль для HKDF — общий контекст обеих сторон.
        salt = sha256(client_pub_raw + self._server_pub_raw)[:16]
        self._session_key = derive_session_key(self._server_priv, client_pub_raw, salt)

        signed_message = client_pub_raw + self._server_pub_raw
        signing_key = (
            self._impostor_priv
            if self._attack == "mitm_handshake"
            else self._dispatcher_priv
        )
        signature = signing_key.sign(signed_message, ec.ECDSA(hashes.SHA256()))

        sig_len = len(signature).to_bytes(2, "big")
        return b"HELLO\x01" + self._server_pub_raw + sig_len + signature

    # ---- Зашифрованный обмен ----------------------------------------------

    def _handle_enc(self, packet: bytes) -> bytes:
        if self._session_key is None:
            return b"ERR\x00no session"
        if len(packet) < 3 + 12 + 16:
            return b"ERR\x00short enc"
        nonce = packet[3:15]
        ct = packet[15:]
        try:
            plaintext = aesgcm_decrypt(self._session_key, nonce, ct)
        except ValueError:
            return b"ERR\x00decrypt"

        try:
            response_bytes = self._handle_command(plaintext)
        except Exception as e:  # noqa: BLE001
            response_bytes = json.dumps({"error": str(e)}).encode("utf-8")

        out_nonce, out_ct = aesgcm_encrypt(self._session_key, response_bytes)
        return b"ENC" + out_nonce + out_ct

    def _handle_command(self, plaintext: bytes) -> bytes:
        if not plaintext.startswith(b"REQ"):
            raise ValueError("bad request envelope")
        cmd_len = plaintext[3]
        cmd = plaintext[4:4 + cmd_len].decode("ascii")
        args_raw = plaintext[4 + cmd_len:]
        args = json.loads(args_raw.decode("utf-8")) if args_raw else {}

        if cmd == "LIST":
            return self._respond_list()
        if cmd == "FETCH":
            return self._respond_fetch(args.get("id", ""))
        if cmd == "SIGNATURES":
            return self._respond_signatures()
        if cmd == "HASHES":
            return self._respond_hashes()
        raise ValueError(f"unknown command: {cmd}")

    # ---- Команды -----------------------------------------------------------

    def _respond_list(self) -> bytes:
        items = [
            {"id": m.module_id, "name": m.name, "version": m.version, "sizeBytes": len(m.payload)}
            for m in self._modules.values()
        ]
        return json.dumps({"modules": items}).encode("utf-8")

    def _respond_fetch(self, module_id: str) -> bytes:
        m = self._modules.get(module_id)
        if m is None:
            return json.dumps({"error": f"unknown module {module_id}"}).encode("utf-8")
        payload = m.payload
        if self._attack == "file_tamper" and module_id == self._tampered_module_id:
            # Портим один байт середины — хеш не сойдётся.
            mid = len(payload) // 2
            tampered = bytearray(payload)
            tampered[mid] ^= 0xFF
            payload = bytes(tampered)
        return json.dumps(
            {
                "id": module_id,
                "fileBase64": _b64(payload),
            }
        ).encode("utf-8")

    def _respond_signatures(self) -> bytes:
        result = []
        for m in self._modules.values():
            sig = m.signature
            if self._attack == "signature_tamper" and m.module_id == self._tampered_module_id:
                # Подменяем подпись на случайные байты той же длины.
                sig = os.urandom(len(sig))
            result.append({"id": m.module_id, "signatureBase64": _b64(sig)})
        return json.dumps({"signatures": result}).encode("utf-8")

    def _respond_hashes(self) -> bytes:
        result = [
            {"id": m.module_id, "expectedHashSha256Base64": _b64(m.expected_hash)}
            for m in self._modules.values()
        ]
        return json.dumps({"hashes": result}).encode("utf-8")


def _b64(data: bytes) -> str:
    import base64

    return base64.b64encode(data).decode("ascii")


__all__ = ["DispatcherStub"]
