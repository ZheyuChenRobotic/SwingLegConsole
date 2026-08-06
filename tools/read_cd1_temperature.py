from __future__ import annotations

"""Read all 16 temperatures through the PC-side main-program stream."""

import argparse
import sys
import threading
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.temperature import TemperatureSnapshot, TemperatureStreamClient


def main() -> int:
    parser = argparse.ArgumentParser(description="Read CD1 temperatures without deployment.")
    parser.add_argument("--duration", type=float, default=15.0)
    args = parser.parse_args()
    if not 1.0 <= args.duration <= 300.0:
        parser.error("--duration must be between 1 and 300 seconds")

    settings = load_cd1_connection_defaults()
    monitor = TemperatureStreamClient(
        identity_host=str(settings["host"]),
        port=int(settings["port"]),
        username=str(settings["username"]),
        auth_mode="password",
        password=str(settings["ssh_password"]),
        key_path="",
        known_hosts_path=ROOT / "test-data" / "temperature_known_hosts",
        sudo_password=str(settings["sudo_password"]),
        source_identity_host=str(settings["identity_host"]),
        fallback_hosts=(str(settings["identity_host"]),),
        sample_interval=0.2,
        stale_timeout=3.0,
    )
    latest: TemperatureSnapshot | None = None
    errors: list[str] = []

    def received(snapshot: TemperatureSnapshot) -> None:
        nonlocal latest
        latest = snapshot

    def failed(exc: Exception) -> None:
        errors.append(str(exc))

    timer = threading.Timer(args.duration, monitor.stop)
    timer.start()
    try:
        monitor.run(received, on_error=failed)
    finally:
        timer.cancel()
        monitor.stop()

    if latest is None:
        print(f"TEMPERATURE_CAPTURE_FRAMES=0 errors={len(errors)}")
        return 2
    print(f"TEMPERATURE_CAPTURE_FRAMES={latest.frames}")
    for (leg, joint), sample in sorted(latest.joints.items()):
        print(
            f"TEMP_RESULT leg={leg} joint={joint} "
            f"motor={sample.motor_celsius:.2f}C "
            f"driver={sample.driver_celsius:.2f}C"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
