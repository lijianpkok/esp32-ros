"""Create an ESP32 TLS identity and a Windows-user-bound RosCarApp pairing file."""

import argparse
import base64
import ctypes
from ctypes import wintypes
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path
import secrets

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID


class DataBlob(ctypes.Structure):
    _fields_ = [("size", wintypes.DWORD), ("data", ctypes.POINTER(ctypes.c_ubyte))]


def protect_for_windows_user(data):
    crypt32 = ctypes.WinDLL("crypt32", use_last_error=True)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    protect = crypt32.CryptProtectData
    protect.argtypes = [
        ctypes.POINTER(DataBlob), wintypes.LPCWSTR, ctypes.c_void_p, ctypes.c_void_p,
        ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(DataBlob),
    ]
    protect.restype = wintypes.BOOL
    kernel32.LocalFree.argtypes = [ctypes.c_void_p]
    kernel32.LocalFree.restype = ctypes.c_void_p

    source = (ctypes.c_ubyte * len(data)).from_buffer_copy(data)
    protected = DataBlob()
    # CRYPTPROTECT_UI_FORBIDDEN. The default scope is the current user.
    if not protect(ctypes.byref(DataBlob(len(data), source)), None, None, None, None, 1, ctypes.byref(protected)):
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        return ctypes.string_at(protected.data, protected.size)
    finally:
        kernel32.LocalFree(protected.data)


def create_pairing(directory):
    private_key = ec.generate_private_key(ec.SECP256R1())
    public_key = private_key.public_key()
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "ros-car-v1")])
    now = datetime.now(timezone.utc)
    certificate = (
        x509.CertificateBuilder()
        .subject_name(name)
        .issuer_name(name)
        .public_key(public_key)
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - timedelta(days=1))
        .not_valid_after(now + timedelta(days=3650))
        .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
        .sign(private_key, hashes.SHA256())
    )
    encoded_public_key = public_key.public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo
    )
    pin = base64.b64encode(hashlib.sha256(encoded_public_key).digest()).decode("ascii")
    token = secrets.token_hex(32)
    payload = json.dumps({"schema": 1, "pin": pin, "token": token}).encode("ascii")
    protected = protect_for_windows_user(payload)

    directory.mkdir(parents=True)
    (directory / "ros_chat_certificate.der").write_bytes(
        certificate.public_bytes(serialization.Encoding.DER)
    )
    (directory / "ros_chat_private_key.der").write_bytes(
        private_key.private_bytes(
            serialization.Encoding.DER,
            serialization.PrivateFormat.PKCS8,
            serialization.NoEncryption(),
        )
    )
    (directory / "ros_chat_auth_digest.bin").write_bytes(hashlib.sha256(token.encode("ascii")).digest())
    (directory / "ros-car-v1.xiaozhi-pair").write_bytes(protected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="new private directory for this device's identity and pairing file")
    args = parser.parse_args()
    directory = args.directory.resolve()
    if directory.exists():
        parser.error("the identity directory already exists; reuse it for normal rebuilds")
    create_pairing(directory)
    print(f"Created a Windows pairing file at {directory / 'ros-car-v1.xiaozhi-pair'}")


if __name__ == "__main__":
    main()
