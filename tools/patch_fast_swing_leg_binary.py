from __future__ import annotations

import hashlib
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / "swing-leg-test-260603" / "swing_leg_run"
OUTPUT = ROOT / "payload" / "swing_leg_run_fast"
PREWARM_OUTPUT = ROOT / "payload" / "swing_leg_run_prewarm"

EXPECTED_SOURCE_SHA256 = "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d"
COUNTDOWN_OFFSET = 0x3B44
EXPECTED_INSTRUCTION = bytes.fromhex("b4 00 80 52")  # mov w20, #5
SKIP_COUNTDOWN = bytes.fromhex("18 00 00 14")  # b 0x3ba4
PREWARM_STUB = bytes.fromhex(
    "88 15 80 d2"  # mov x8, #172 (getpid)
    "01 00 00 d4"  # svc #0
    "61 02 80 52"  # mov w1, #19 (SIGSTOP)
    "28 10 80 d2"  # mov x8, #129 (kill)
    "01 00 00 d4"  # svc #0
    "13 00 00 14"  # b 0x3ba4
)


def main() -> int:
    data = bytearray(SOURCE.read_bytes())
    actual_hash = hashlib.sha256(data).hexdigest()
    if actual_hash != EXPECTED_SOURCE_SHA256:
        raise RuntimeError(f"unexpected source binary sha256: {actual_hash}")
    current = bytes(data[COUNTDOWN_OFFSET : COUNTDOWN_OFFSET + 4])
    if current != EXPECTED_INSTRUCTION:
        raise RuntimeError(f"unexpected countdown instruction: {current.hex()}")
    data[COUNTDOWN_OFFSET : COUNTDOWN_OFFSET + 4] = SKIP_COUNTDOWN
    OUTPUT.write_bytes(data)
    OUTPUT.chmod(0o755)
    print(f"OUTPUT={OUTPUT}")
    print(f"SHA256={hashlib.sha256(data).hexdigest()}")
    print("COUNTDOWN=removed")
    prewarm = bytearray(SOURCE.read_bytes())
    prewarm[COUNTDOWN_OFFSET : COUNTDOWN_OFFSET + len(PREWARM_STUB)] = PREWARM_STUB
    PREWARM_OUTPUT.write_bytes(prewarm)
    PREWARM_OUTPUT.chmod(0o755)
    print(f"PREWARM_OUTPUT={PREWARM_OUTPUT}")
    print(f"PREWARM_SHA256={hashlib.sha256(prewarm).hexdigest()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
