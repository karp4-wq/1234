"""
Криптопримитивы для протокола обновлений КП2.

Стек: ECDH-P256 + HKDF-SHA256 → ключ AES-256-GCM для канала.
Подписи модулей — ECDSA-P256/SHA-256.

API задуман как самодостаточный набор функций, чтобы участник мог
пользоваться им и в trusted-коде, и в скелете handshake.

Главная функция для участника — :func:`establish_secure_channel`. Она
выполняет два обмена с Диспетчером (ClientHello/ServerHello) и возвращает
:class:`SecureSession`, готовый для шифрованных команд.
"""

from __future__ import annotations

import os
from typing import TYPE_CHECKING

from cryptography.exceptions import InvalidSignature, InvalidTag
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric import utils as asym_utils
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

if TYPE_CHECKING:
    from .session import SecureSession
    from .transport import UpdateTransport


# ---- Низкоуровневые примитивы ----------------------------------------------


def sha256(data: bytes) -> bytes:
    """Посчитать SHA-256 от байтов. Возвращает 32 байта."""
    digest = hashes.Hash(hashes.SHA256())
    digest.update(data)
    return digest.finalize()


def ecdsa_verify(public_key_pem: bytes, signature_der: bytes, message: bytes) -> bool:
    """
    Проверить подпись ECDSA-P256/SHA-256.

    :param public_key_pem: PEM-кодированный публичный ключ (SubjectPublicKeyInfo).
    :param signature_der: DER-кодированная подпись.
    :param message: сообщение (байты), которое подписывалось.
    :return: True, если подпись верна.
    """
    try:
        pub = serialization.load_pem_public_key(public_key_pem)
        if not isinstance(pub, ec.EllipticCurvePublicKey):
            return False
        pub.verify(signature_der, message, ec.ECDSA(hashes.SHA256()))
        return True
    except (InvalidSignature, ValueError, TypeError):
        return False


def generate_ephemeral_keypair() -> tuple[ec.EllipticCurvePrivateKey, bytes]:
    """
    Сгенерировать эфемерную пару ECDH-P256.
    Возвращает (private_key, public_key_raw_uncompressed).
    """
    priv = ec.generate_private_key(ec.SECP256R1())
    pub_raw = priv.public_key().public_bytes(
        encoding=serialization.Encoding.X962,
        format=serialization.PublicFormat.UncompressedPoint,
    )
    return priv, pub_raw


def derive_session_key(my_priv: ec.EllipticCurvePrivateKey, peer_pub_raw: bytes, salt: bytes) -> bytes:
    """ECDH(secp256r1) → HKDF-SHA256 → 32-байтовый AES-GCM ключ."""
    peer_pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), peer_pub_raw)
    shared = my_priv.exchange(ec.ECDH(), peer_pub)
    return HKDF(
        algorithm=hashes.SHA256(),
        length=32,
        salt=salt,
        info=b"AGTS-CybP02-channel-v1",
    ).derive(shared)


def aesgcm_encrypt(key: bytes, plaintext: bytes, associated: bytes = b"") -> tuple[bytes, bytes]:
    """Шифрует AES-256-GCM. Возвращает (nonce, ciphertext_with_tag)."""
    nonce = os.urandom(12)
    ct = AESGCM(key).encrypt(nonce, plaintext, associated)
    return nonce, ct


def aesgcm_decrypt(key: bytes, nonce: bytes, ciphertext: bytes, associated: bytes = b"") -> bytes:
    """Дешифрует AES-256-GCM. Кидает ValueError при провале аутентификации."""
    try:
        return AESGCM(key).decrypt(nonce, ciphertext, associated)
    except InvalidTag as e:
        raise ValueError("AES-GCM: аутентификация не прошла (возможна подмена)") from e


# ---- Handshake (готовый для участника) -------------------------------------


def establish_secure_channel(
    transport: "UpdateTransport",
    trusted_pubkey_pem: bytes,
    report=None,
) -> "SecureSession":
    """
    Готовый handshake клиента: выполняет два обмена с Диспетчером и возвращает
    объект защищённой сессии.

    Протокол:

    1. Клиент генерирует ephemeral keypair и шлёт ClientHello
       ``b"HELLO\\x00" || client_pub_raw(65)``.
    2. Сервер отвечает ServerHello:
       ``b"HELLO\\x01" || server_pub_raw(65) || sig_len(2 bytes BE) || signature(DER)``.
       Подпись делается долгосрочным ключом Диспетчера (ECDSA-P256/SHA-256)
       по сообщению ``client_pub_raw || server_pub_raw``.
    3. Клиент верифицирует подпись доверенным ключом ``trusted_pubkey_pem``.
       Если подпись битая — handshake считается проваленным (исключение).
    4. Из (my_priv, server_pub) выводится ECDH-секрет и через HKDF — ключ AES-GCM.

    Возвращённый :class:`SecureSession` инкапсулирует ключ и transport.
    """
    from .session import SecureSession  # локальный импорт, чтобы избежать циклов

    my_priv, my_pub_raw = generate_ephemeral_keypair()

    hello = b"HELLO\x00" + my_pub_raw
    resp = transport.send_raw(hello)
    if not resp.startswith(b"HELLO\x01"):
        raise RuntimeError("Диспетчер вернул некорректный ServerHello")
    body = resp[6:]
    if len(body) < 65 + 2:
        raise RuntimeError("ServerHello: некорректная длина пакета")
    server_pub_raw = body[:65]
    sig_len = int.from_bytes(body[65:67], "big")
    signature = body[67:67 + sig_len]
    if len(signature) != sig_len:
        raise RuntimeError("ServerHello: некорректная длина подписи")

    signed_message = my_pub_raw + server_pub_raw
    if not ecdsa_verify(trusted_pubkey_pem, signature, signed_message):
        raise RuntimeError(
            "ServerHello: подпись Диспетчера не прошла верификацию — возможный MITM"
        )

    # Соль = младшая половина обоих ephemeral-ключей (фиксируем общий контекст).
    salt = sha256(my_pub_raw + server_pub_raw)[:16]
    session_key = derive_session_key(my_priv, server_pub_raw, salt)

    session = SecureSession(transport=transport, key=session_key)
    if report is not None:
        try:
            report.secure_channel_established = True
        except Exception:
            pass
        session.attach_report(report)
    return session


__all__ = [
    "aesgcm_decrypt",
    "aesgcm_encrypt",
    "derive_session_key",
    "ecdsa_verify",
    "establish_secure_channel",
    "generate_ephemeral_keypair",
    "sha256",
]
