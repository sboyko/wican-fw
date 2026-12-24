"""Sign the ESP-IDF 5.5 bootloader with two distinct Secure Boot V2 keys."""

import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.hazmat.primitives.serialization import load_pem_private_key


def public_numbers(path):
    key = load_pem_private_key(path.read_bytes(), password=None)
    if not isinstance(key, rsa.RSAPrivateKey) or key.key_size != 3072:
        raise ValueError(f"Expected an RSA-3072 signing key at {path}")
    return key.public_key().public_numbers()


def sign(directory, primary, backup):
    print("[WiCAN] sign_bootloader.py started", flush=True)

    unsigned = directory / "bootloader-unsigned.bin"
    output = directory / "bootloader.bin"
    # Do not leave IDF's single-signature image available if signing fails.
    if not unsigned.is_file() or not unsigned.stat().st_size:
        raise ValueError(f"Missing unsigned bootloader at {unsigned}")
    output.unlink(missing_ok=True)
    if public_numbers(primary) == public_numbers(backup):
        raise ValueError("The backup key must differ from the primary key")

    # Always start from the unsigned image, even on incremental builds.
    with TemporaryDirectory(dir=directory) as work:
        image = Path(work) / "signed.bin"
        tool = [sys.executable, "-m", "espsecure"]
        subprocess.run(tool + ["sign_data", "--version", "2", "--keyfile",
                               primary, backup, "--output", image, unsigned], check=True)
        for key in (primary, backup):
            subprocess.run(tool + ["verify_signature", "--version", "2",
                                   "--keyfile", key, image], check=True)
        image.replace(output)
        print("[WiCAN] Bootloader signed and verified with both RSA-3072 keys", flush=True)


if __name__ == "__main__":
    sign(*map(Path, sys.argv[1:]))
