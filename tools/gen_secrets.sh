#!/bin/bash
# Creates secrets/ (OTA signing key, Matter setup code). Needs the activated ESP-IDF environment.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077

if ! mkdir secrets 2>/dev/null; then
    echo "secrets/ already exists, refusing to overwrite it." >&2
    exit 1
fi
trap 'rm -rf secrets' ERR # only reached after our own mkdir

python - > secrets/chip_project_config.h <<'EOF'
import base64, hashlib, secrets
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

P256_ORDER = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551


def spake2p_verifier(passcode):
    """w0 || L as in the Matter spec, with the SDK's default salt and iteration count."""
    ws = hashlib.pbkdf2_hmac("sha256", passcode.to_bytes(4, "little"), b"SPAKE2P Key Salt", 1000, 80)
    w0, w1 = (int.from_bytes(half, "big") % P256_ORDER for half in (ws[:40], ws[40:]))
    point = ec.derive_private_key(w1, ec.SECP256R1()).public_key()
    return base64.b64encode(
        w0.to_bytes(32, "big") + point.public_bytes(Encoding.X962, PublicFormat.UncompressedPoint)
    ).decode()


# Known pair from CHIPDeviceConfig.h
assert spake2p_verifier(20202021) == (
    "uWFwqugDNGiEck/po7KHwwMwwqZgN10XuyBajPGuyzUEV/iree4lOrao5GuwnlQ65CJzbeUB49s31EH+NEkg0JVI5MGCQGMMT/SRPFNRODm3wH/"
    "MBiehuFc6FJ/NH6Rmzw=="
)

# Invalid per Matter spec, plus the public default
bad_passcodes = {int(str(d) * 8) for d in range(1, 10)} | {12345678, 87654321, 20202021}
while (passcode := 1 + secrets.randbelow(99999998)) in bad_passcodes:
    pass
# 0 is a valid discriminator, but the SDK treats it as "not configured"
while (discriminator := 1 + secrets.randbelow(4095)) == 3840:
    pass

print(f"""#pragma once
#define CHIP_DEVICE_CONFIG_USE_TEST_SETUP_PIN_CODE {passcode}
#define CHIP_DEVICE_CONFIG_USE_TEST_SETUP_DISCRIMINATOR {discriminator}
#define CHIP_DEVICE_CONFIG_USE_TEST_SPAKE2P_VERIFIER "{spake2p_verifier(passcode)}\"""")
EOF

espsecure generate-signing-key --version 2 --scheme rsa3072 secrets/ota_signing_key.pem

echo
echo "WARNING: back up secrets/ now. Without ota_signing_key.pem no OTA update can ever be installed"
echo "again (only USB flashing), and chip_project_config.h holds the pairing code."
